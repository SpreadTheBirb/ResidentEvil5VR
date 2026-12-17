#include "culling_patch.h"
#include "d3d9_hooks.h"
#include "aim_finder.h"
#include "camera_rig_hook.h"
#include "../render/stereo_test.h"
#include "../util/log.h"
#include "../vr/xr_input.h"

#include <MinHook.h>
#include <windows.h>
#include <intrin.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

// ---- Why (2026-09-11) --------------------------------------------------
// VR culling was "god awful": the game only draws what its own camera can
// see, but the headset shows a wider view and the head turns independently
// of the game camera. Widening the game FOV was tried and removed - even
// 165 deg vertical is only +-85 deg horizontal at 16:9, so anything over
// the shoulder stays outside any frustum around the game's forward.
//
// Found by walking the camera data flow with F5 watchpoints (controller
// output -> main camera -> the renderer's readers) and the code dump:
//
//   re5dx9.exe+435A90  bool Camera::IsSphereVisible(const float sphere[4])
//     thiscall on a camera, sphere = (x, y, z, radius), ret 4. Tests the
//     sphere against six planes stored in the camera at +0xE0, +0xF0,
//     +0x100, +0x110, +0x120, +0x130 (each nx, ny, nz, d): returns 0 as
//     soon as dot(n, centre) + d < -radius for any plane, else 1.
//
// The model draw-list builder calls it per object for each camera
// (+3E4845), and on a model's bounding sphere at model+0x2D0 (+3E4288).
// While VR is on this detour answers "visible" every time; flat screen is
// untouched. It also counts how often the game WOULD have culled, so the
// log shows whether this is the test that matters for what's missing.
//
// Open question at the time of writing: level geometry may be culled by a
// different routine (a box test?) - being checked separately.

extern "C" volatile unsigned char g_shadowLodOverrideActive = 0;
extern "C" float g_shadowCascadeLodScale = 1.0f / (0.5f * 1.483f);
extern "C" void* g_shadowMode1LodTrampoline = nullptr;
extern "C" void* g_shadowMode1LodResume = nullptr;
extern "C" void* g_shadowMode0LodTrampoline = nullptr;
extern "C" void* g_shadowMode0LodResume = nullptr;

__declspec(naked) void ShadowMode1LodDiv_Stub()
{
    __asm {
        pushfd
        cmp byte ptr [g_shadowLodOverrideActive], 0
        je use_orig_m1
        popfd
        divss xmm1, dword ptr [g_shadowCascadeLodScale]
        jmp dword ptr [g_shadowMode1LodResume]
    use_orig_m1:
        popfd
        jmp dword ptr [g_shadowMode1LodTrampoline]
    }
}

__declspec(naked) void ShadowMode0LodDiv_Stub()
{
    __asm {
        pushfd
        cmp byte ptr [g_shadowLodOverrideActive], 0
        je use_orig_m0
        popfd
        divss xmm0, dword ptr [g_shadowCascadeLodScale]
        jmp dword ptr [g_shadowMode0LodResume]
    use_orig_m0:
        popfd
        jmp dword ptr [g_shadowMode0LodTrampoline]
    }
}

namespace {

constexpr uintptr_t kOffSphereVisible = 0x435A90;
constexpr uintptr_t kOffSCameraSphereVisible = 0x042190;
constexpr uintptr_t kOffSCameraAABBVisible = 0x042300;
constexpr uintptr_t kOffSCameraUpdateViewportsTail = 0x041F8C;
constexpr uintptr_t kOffSRenderSetCameraMatricesTail = 0x1F2C72;
constexpr uintptr_t kOffBioModelCullFrustum = 0x430DA0;
constexpr uintptr_t kOffPlayerVtable0 = 0x0077FDF0;
constexpr uintptr_t kOffShadowDraw = 0x22D230;
constexpr uintptr_t kOffShadowMode1LodDiv = 0x22D3A8;
constexpr uintptr_t kOffShadowMode0LodDiv = 0x22EA11;
constexpr uintptr_t kOffShadowRecvPrepared = 0x237E51;
constexpr uintptr_t kOffShadowSetSize = 0x23C8A0;
constexpr uintptr_t kOffCameraGetProjectionMatrix = 0x435C50;
constexpr uintptr_t kRetOffShadowBuildCascadeProj = 0x2398C6;

constexpr float kVrMainEffectiveProj22 = 3.2f;
constexpr float kShadowCascadeEffectiveProj22 = 1.483f; // cot(68 deg / 2), matches shadow FOV
constexpr float kShadowCascadeMaxFovDeg = 68.0f;        // tighter crisp cascades while covering feet/ledges
constexpr float kShadowCascadeMaxAspect = 1.45f;        // replaces bogus 2.000 SBS double-wide backbuffer aspect

bool g_shadowLodDivHooksOk = false;

typedef bool(__fastcall* SphereVisible_t)(void* camera, void* edxUnused, const float* sphere);
SphereVisible_t g_origSphereVisible = nullptr;

typedef bool(__fastcall* SCameraSphereVisible_t)(void* sCam, void* edxUnused, int viewportIdx, const float* pos, float radius);
SCameraSphereVisible_t g_origSCameraSphereVisible = nullptr;

typedef bool(__fastcall* SCameraAABBVisible_t)(void* sCam, void* edxUnused, int viewportIdx, const void* aabb);
SCameraAABBVisible_t g_origSCameraAABBVisible = nullptr;

typedef int(__fastcall* BioModelCullFrustum_t)(void* model, void* edxUnused, void* renderCtx);
BioModelCullFrustum_t g_origBioModelCullFrustum = nullptr;
uintptr_t g_playerVtable0 = 0;

typedef void(__fastcall* ShadowDraw_t)(void* shadow, void* edxUnused, void* renderCtx);
ShadowDraw_t g_origShadowDraw = nullptr;

typedef void(__fastcall* ShadowSetSize_t)(void* shadow, void* edxUnused, unsigned int size);
ShadowSetSize_t g_origShadowSetSize = nullptr;

typedef void*(__fastcall* CameraGetProj_t)(void* camera, void* edxUnused, float* outMatrix);
CameraGetProj_t g_origCameraGetProj = nullptr;

uintptr_t g_exeBase = 0;
std::atomic<float> g_lastVrMainLodScale{ 0.0f };

bool ComputeLodScaleFromSRender(uintptr_t base, float effectiveProj22, float* outLodScale)
{
    if (!base || !(effectiveProj22 > 0.0f) || !outLodScale)
        return false;
    __try {
        unsigned char* sRender = *reinterpret_cast<unsigned char**>(base + 0xE345D4);
        if (!sRender)
            return false;
        const float baseLodDist = *reinterpret_cast<const float*>(sRender + 0x28);
        if (!(baseLodDist > 0.01f && baseLodDist < 1e6f))
            return false;
        *outLodScale = 1.0f / (baseLodDist * effectiveProj22);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

unsigned char* ReadRenderViewSafe(void* renderCtx, unsigned char* outViewType)
{
    if (!renderCtx)
        return nullptr;
    __try {
        unsigned char* rv = *reinterpret_cast<unsigned char**>(static_cast<unsigned char*>(renderCtx) + 8);
        if (rv && outViewType)
            *outViewType = *reinterpret_cast<const unsigned char*>(rv + 0x1FC);
        return rv;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return nullptr;
    }
}

bool WriteLodScaleSafe(unsigned char* renderView, float val, float* outPrev)
{
    if (!renderView)
        return false;
    __try {
        float* pLodScale = reinterpret_cast<float*>(renderView + 0x1F0);
        if (outPrev)
            *outPrev = *pLodScale;
        *pLodScale = val;
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

int __fastcall hkBioModelCullFrustum(void* model, void* edxUnused, void* renderCtx)
{
    if (!CameraRigHook_IsVrActive() || !model || !renderCtx)
        return g_origBioModelCullFrustum(model, edxUnused, renderCtx);
    __try {
        const unsigned char* rv = *reinterpret_cast<const unsigned char* const*>(
            static_cast<const unsigned char*>(renderCtx) + 8);
        if (!rv)
            return g_origBioModelCullFrustum(model, edxUnused, renderCtx);
        const unsigned char viewType = *reinterpret_cast<const unsigned char*>(rv + 0x1FC);
        const bool isShadowCast = (viewType == 8 || viewType == 0x80);
        if (!isShadowCast && viewType != 1 && viewType != 4)
            return g_origBioModelCullFrustum(model, edxUnused, renderCtx);

        const uintptr_t vt = *reinterpret_cast<const uintptr_t*>(model);
        const bool isPlayer = g_playerVtable0 && vt && (*reinterpret_cast<const uintptr_t*>(vt) == g_playerVtable0);
        if (isPlayer)
            return 0x3F;
        if (isShadowCast)
            return g_origBioModelCullFrustum(model, edxUnused, renderCtx);

        const unsigned char* m = static_cast<const unsigned char*>(model);
        const unsigned int jointCount = *reinterpret_cast<const unsigned int*>(m + 0x314);
        const void* joints = *reinterpret_cast<void* const*>(m + 0x318);
        if (jointCount >= 8 && jointCount <= 512 && joints != nullptr)
            return 0x3F; // keep MainScene / ShadowRecv skinned characters visible in wide VR peripheral view
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
    return g_origBioModelCullFrustum(model, edxUnused, renderCtx);
}

bool ReadShadowLightDirSafe(void* shadow, float outDir[3])
{
    if (!shadow || !outDir)
        return false;
    __try {
        const float* ld = reinterpret_cast<const float*>(static_cast<const unsigned char*>(shadow) + 0x100);
        if (!std::isfinite(ld[0]) || !std::isfinite(ld[1]) || !std::isfinite(ld[2]))
            return false;
        const float len = std::sqrt(ld[0] * ld[0] + ld[1] * ld[1] + ld[2] * ld[2]);
        if (!(len > 0.05f && len < 1e3f))
            return false;
        outDir[0] = ld[0] / len;
        outDir[1] = ld[1] / len;
        outDir[2] = ld[2] / len;
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

void __fastcall hkShadowSetSize(void* shadow, void* edxUnused, unsigned int size)
{
    if (size == 0x400u)
        size = 0x800u; // upgrade HIGH 1024x1024 shadow map to 2048x2048
    g_origShadowSetSize(shadow, edxUnused, size);
}

void __fastcall hkShadowDraw(void* shadow, void* edxUnused, void* renderCtx)
{
    const bool vrActive = CameraRigHook_IsVrActive() && !StereoTest_IsInTheatre();
    if (!vrActive || !renderCtx) {
        if (!vrActive)
            g_shadowLodOverrideActive = 0;
        g_origShadowDraw(shadow, edxUnused, renderCtx);
        return;
    }

    unsigned char viewType = 0;
    unsigned char* renderView = ReadRenderViewSafe(renderCtx, &viewType);

    const uintptr_t base = g_exeBase ? g_exeBase : reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    float shadowLodScale = 0.0f;
    if (!ComputeLodScaleFromSRender(base, kShadowCascadeEffectiveProj22, &shadowLodScale))
        shadowLodScale = 1.0f / (0.5f * kShadowCascadeEffectiveProj22);
    g_shadowCascadeLodScale = shadowLodScale;
    g_shadowLodOverrideActive = 1;

    if (shadow && viewType == 1 && g_origShadowSetSize != nullptr) {
        __try {
            const unsigned int curSize = *reinterpret_cast<const unsigned int*>(
                static_cast<const unsigned char*>(shadow) + 0x2D4);
            if (curSize == 0x400u)
                g_origShadowSetSize(shadow, nullptr, 0x800u);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
        }
    }

    bool beganShadowDraw = false;
    if (viewType == 1) {
        float lightDir[3] = {};
        const bool haveLightDir = ReadShadowLightDirSafe(shadow, lightDir);
        CameraRigHook_BeginShadowDraw(shadow, haveLightDir ? lightDir : nullptr);
        beganShadowDraw = true;
    }

    float savedLodScale = 0.0f;
    bool restored = false;
    if (!g_shadowLodDivHooksOk && renderView && viewType == 1)
        restored = WriteLodScaleSafe(renderView, shadowLodScale, &savedLodScale);

    g_origShadowDraw(shadow, edxUnused, renderCtx);

    if (restored && renderView)
        WriteLodScaleSafe(renderView, savedLodScale, nullptr);
    if (beganShadowDraw)
        CameraRigHook_EndShadowDraw();
}

void* __fastcall hkCameraGetProjectionMatrix(void* camera, void* edxUnused, float* outMatrix)
{
    if (CameraRigHook_IsVrActive() && !StereoTest_IsInTheatre() && camera && g_exeBase != 0) {
        const uintptr_t retOff = reinterpret_cast<uintptr_t>(_ReturnAddress()) - g_exeBase;
        if (retOff == kRetOffShadowBuildCascadeProj) {
            unsigned char fakeCam[0x28];
            bool copied = false;
            __try {
                std::memcpy(fakeCam, camera, sizeof(fakeCam));
                copied = true;
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                copied = false;
            }
            if (copied) {
                float* pAspect = reinterpret_cast<float*>(fakeCam + 0x20);
                if (*pAspect > kShadowCascadeMaxAspect && *pAspect < 10.0f)
                    *pAspect = kShadowCascadeMaxAspect;
                float* pFov = reinterpret_cast<float*>(fakeCam + 0x24);
                if (*pFov > kShadowCascadeMaxFovDeg && *pFov < 179.9f)
                    *pFov = kShadowCascadeMaxFovDeg;
                return g_origCameraGetProj(fakeCam, edxUnused, outMatrix);
            }
        }
    }
    return g_origCameraGetProj(camera, edxUnused, outMatrix);
}

volatile LONG g_calls = 0;
volatile LONG g_wouldCull = 0;
unsigned long long g_lastReportMs = 0;
// A camera the game really uses, caught from the sphere test, so a watchpoint
// can be put on its frustum planes.
std::atomic<void*> g_lastCamera{ nullptr };

// The frustum planes this test reads, pushed outward (2026-09-17).
//
// Answering "visible" here covers everything that asks THIS function, and in
// normal play that is enough because the camera rig hook is also widening the
// game's own culling FOV every frame. During a cutscene it is not: the game
// drives its own camera, our hook never runs, the FOV stays narrow, and
// whatever else culls against these planes starts removing scenery at the
// edges of a headset view that is far wider than the game thinks it is.
//
// The planes are stored in the camera at +0xE0 through +0x130, each as a
// normal and a distance. Adding to the distance moves a plane outward without
// touching its direction, so the shape of the frustum is kept and only its
// reach changes. Cutscenes only: in normal play this would hand the renderer
// far more to draw for nothing, and the frame budget is not free.
constexpr uintptr_t kOffFrustumPlanes[6] = { 0xE0, 0xF0, 0x100, 0x110, 0x120, 0x130 };
constexpr float kPlanePushOut = 100000.0f;

// MOVE IT TO THE EYE, THEN WIDEN IT (2026-09-26, user: "so do proper culling
// then", after "the culling not rendering 360 degrees basically").
//
// Everything before this only ever pushed the planes OUTWARD, which makes the
// game camera's frustum bigger while leaving it exactly where the game camera
// is. That is an approximation, and a bad one whenever the eye and the camera
// disagree: to cover a metre of disagreement it has to grow by a metre in
// every direction, which is why the working value was four thousand units and
// why it still left gaps at the edges.
//
// A plane is n.x + d = 0, so translating the whole frustum by delta gives
// n.(x - delta) + d = 0, which is d' = d - n.delta. One dot product per plane,
// no change of shape, and the frustum ends up centred on the eye. That is what
// culling from where you are actually looking means, rather than culling from
// where the game thinks you are and over-compensating.
//
// The widening stays on top of it, because the headset sees a wider angle than
// the game's own FOV and translation cannot fix an angle - but it no longer
// has to cover the distance as well, which is most of what it was for.
// A SUPERSET, ALWAYS (2026-09-26, user: "culling is worse").
//
// Translating is not the safe edit that widening was. Widening can only ever
// ADD to what is drawn. A translation moves the far side in as it moves the
// near side out, and this hook fires for every frustum the game builds, not
// only the one the eye looks through - so anything built for a shadow pass or
// a second camera got shoved sideways by the eye offset and lost geometry it
// needed. Worse in exactly the way the user described.
//
// For a unit normal, n.delta can never exceed |delta|. So translating by delta
// and widening by |delta| gives
//
//     d' = d - n.delta + |delta|  >=  d
//
// on every plane: the new frustum CONTAINS the old one, whatever the hook was
// called for and however far the eye has wandered. Eye-centred where that
// helps, and never less than the game asked for anywhere else.
void AdjustPlanes(float (*planes)[4], const float delta[3], float totalBy)
{
    if (!planes || !(totalBy >= 0.0f && totalBy < 1e6f))
        return;
    for (int i = 0; i < 6; ++i) {
        const float nx = planes[i][0], ny = planes[i][1], nz = planes[i][2];
        const float len2 = nx * nx + ny * ny + nz * nz;
        if (len2 < 0.5f || len2 > 2.0f)
            return;
    }
    float move[3] = {};
    if (delta) {
        for (int k = 0; k < 3; ++k) {
            if (!(delta[k] > -1e6f && delta[k] < 1e6f))
                return;
            move[k] = delta[k];
        }
    }
    for (int i = 0; i < 6; ++i) {
        float* plane = planes[i];
        const float len2 = plane[0] * plane[0] + plane[1] * plane[1] + plane[2] * plane[2];
        if (len2 > 1e-6f) {
            const float invLen = 1.0f / std::sqrt(len2);
            plane[0] *= invLen;
            plane[1] *= invLen;
            plane[2] *= invLen;
            plane[3] *= invLen;
        }
        plane[3] -= plane[0] * move[0] + plane[1] * move[1] + plane[2] * move[2];
        plane[3] += totalBy;
    }
}

void ExpandPlanesInPlace(float (*planes)[4], float by)
{
    if (!(by >= 0.0f && by < 1e5f))
        return;
    AdjustPlanes(planes, nullptr, by);
}

void MoveAndWidenPlanes(float (*planes)[4], const float delta[3], float by)
{
    if (!(by >= 0.0f && by < 1e6f))
        return;
    float reach = 0.0f;
    if (delta) {
        for (int k = 0; k < 3; ++k) {
            if (!(delta[k] > -1e6f && delta[k] < 1e6f))
                return;
        }
        reach = std::sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
    }
    // Push all 6 frustum planes outward by 200,000 units (2 km) in addition to `by + reach`
    // so skyboxes, high crates/roofs, low ground, and peripheral geometry never get culled
    // and always pass the "completely inside frustum" bitmask test in sRender::CullSubmesh.
    AdjustPlanes(planes, delta, by + reach + 200000.0f);
}

void MoveAndWidenFrustum(void* camera, const float delta[3], float by)
{
    if (!camera)
        return;
    auto* bytes = static_cast<unsigned char*>(camera);
    MoveAndWidenPlanes(reinterpret_cast<float(*)[4]>(bytes + kOffFrustumPlanes[0]), delta, by);
}

void WidenFrustum(void* camera, float by)
{
    MoveAndWidenFrustum(camera, nullptr, by);
}

// ---- Where the camera keeps its own position (2026-09-26) ------------------
//
// The stipple during a stomp is not culling and not the model fade. Both were
// ruled out with the log. It is that we replace the view matrix at
// GetViewMatrix and nothing else, so the camera OBJECT never moves - and the
// renderer sorts its transparencies, measures its fade distances and picks its
// detail levels from that object. With the body lock off there is no
// disagreement and no stipple, which is exactly what the user observed; with
// it on, the disagreement is as large as the camera excursion, which is why a
// stomp is the worst case.
//
// To move the object we have to know where in it the position lives, and that
// is findable rather than guessable. We already decode the rendered camera
// position from the shader constants every frame. Whatever field tracks that
// number IS the position. So: scan the object for float triples that match it,
// then keep only the ones that STILL match after the camera has moved a long
// way, several times over. Coincidences do not survive that.
namespace camerafind {

constexpr int kScanBytes = 0x4000; // the fade reads +30D8h, so it is at least this big
constexpr int kMaxCandidates = 96;
// NOT THAT PRECISELY (2026-09-26: "first pass over the camera object - 0
// place(s) hold its position", every round). Zero on the FIRST pass means the
// test was wrong, not that the field is absent - a first pass with a loose
// test should match plenty and then whittle down. The position is decoded out
// of shader constants that have been through a projection and back, so it is
// good to a fraction of a percent rather than to a unit, and at a thousand
// units from the origin that is already several units of error.
constexpr float kTolerance = 3.0f;    // units, plus the relative term below
constexpr float kRelative = 0.004f;   // and four parts in a thousand
constexpr float kMustMove = 40.0f;    // before a round counts, half a metre
constexpr int kRoundsToTrust = 5;

int g_cand[kMaxCandidates];
int g_candCount = 0;
int g_rounds = 0;
bool g_started = false;
bool g_settled = false;
float g_wasAt[3] = {};
unsigned long long g_lastRound = 0;

bool Near(float a, float b)
{
    if (!(b == b) || !(a == a))
        return false;
    float slack = kTolerance + std::fabs(b) * kRelative;
    const float d = a - b;
    return d > -slack && d < slack;
}

std::atomic<void*> g_mainCamera{ nullptr };

// THE WRONG OBJECT (2026-09-26). Zero matches on the first pass, every pass,
// with a perfectly sane camera position to look for - which says the object
// being searched does not hold one. It would not: the sphere test is handed
// the thing that owns the frustum PLANES, and a frustum does not need to know
// where its apex is in world terms.
//
// The object that does is the one the renderer asks for the player view of.
// The rig hook already identifies it, since the player controller sits at a
// known offset inside it, so it hands it over rather than being guessed at.
void Round(void* camera)
{
    if (void* main = g_mainCamera.load(std::memory_order_relaxed))
        camera = main;
    if (!camera || g_settled)
        return;
    float now[3];
    if (!CameraRigHook_LastCameraPosition(now))
        return;
    const unsigned long long ms = GetTickCount64();
    if (ms - g_lastRound < 200)
        return;
    const float moved = std::sqrt((now[0] - g_wasAt[0]) * (now[0] - g_wasAt[0])
        + (now[1] - g_wasAt[1]) * (now[1] - g_wasAt[1]) + (now[2] - g_wasAt[2]) * (now[2] - g_wasAt[2]));
    if (g_started && moved < kMustMove)
        return; // standing still proves nothing: everything still matches
    g_lastRound = ms;
    std::memcpy(g_wasAt, now, sizeof(g_wasAt));

    auto* bytes = static_cast<unsigned char*>(camera);
    __try {
        if (!g_started) {
            g_candCount = 0;
            for (int off = 0; off + 12 <= kScanBytes && g_candCount < kMaxCandidates; off += 4) {
                const float* f = reinterpret_cast<const float*>(bytes + off);
                if (Near(f[0], now[0]) && Near(f[1], now[1]) && Near(f[2], now[2]))
                    g_cand[g_candCount++] = off;
            }
            g_started = true;
            g_rounds = 1;
            Log_Printf("CameraFind: camera at %.1f %.1f %.1f - first pass over the object holds it in %d place(s)",
                now[0], now[1], now[2], g_candCount);
            return;
        }
        int kept = 0;
        for (int i = 0; i < g_candCount; ++i) {
            const float* f = reinterpret_cast<const float*>(bytes + g_cand[i]);
            if (Near(f[0], now[0]) && Near(f[1], now[1]) && Near(f[2], now[2]))
                g_cand[kept++] = g_cand[i];
        }
        g_candCount = kept;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        g_started = false;
        g_candCount = 0;
        return;
    }
    ++g_rounds;
    if (g_candCount == 0) {
        Log_Printf("CameraFind: nothing survived round %d - starting again", g_rounds);
        g_started = false;
        return;
    }
    if (g_rounds < kRoundsToTrust) {
        Log_Printf("CameraFind: round %d, %d place(s) still tracking", g_rounds, g_candCount);
        return;
    }
    g_settled = true;
    char list[256];
    int at = 0;
    for (int i = 0; i < g_candCount && at < static_cast<int>(sizeof(list)) - 12; ++i)
        at += sprintf_s(list + at, sizeof(list) - at, "%s+%X", i ? ", " : "", g_cand[i]);
    Log_Printf("CameraFind: settled after %d rounds - the camera keeps its position at %s", g_rounds, list);
}

// And once it is known, put the eye there while the eye is somewhere else.
// Written every frame, and the game recomputes the field from its own camera
// state every frame, so nothing accumulates and there is nothing to restore.
void PutTheCameraOnTheEye(void* camera, const float delta[3])
{
    if (!g_settled || !camera || !g_candCount)
        return;
    float at[3];
    if (!CameraRigHook_LastCameraPosition(at))
        return;
    // ONLY WHILE THEY DISAGREE (2026-09-26, user: "but does that keep the
    // camera with the body if I sprint up stairs?").
    //
    // It does not, and it is not meant to. That is the departure threshold,
    // which moved from 60 to 90 units in the same build because the log has
    // stair sprints at 66 to 75 and melee at 102 and above. This is a
    // different job: making the renderer agree with the view it is handed.
    //
    // So there is no reason to write anything while the two already agree, and
    // a good reason not to - one of these four fields may be an input to the
    // game own camera smoothing rather than purely an output, and the less it
    // is touched the less there is to find out the hard way. Ten units is well
    // inside the drift between the two placements during ordinary play.
    float eye[3];
    float reach = 0.0f;
    for (int k = 0; k < 3; ++k) {
        if (!(delta[k] > -1e6f && delta[k] < 1e6f))
            return;
        eye[k] = at[k] + delta[k];
        reach += delta[k] * delta[k];
    }
    if (reach < 10.0f * 10.0f)
        return;
    auto* bytes = static_cast<unsigned char*>(camera);
    __try {
        for (int i = 0; i < g_candCount; ++i)
            std::memcpy(bytes + g_cand[i], eye, sizeof(eye));
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
}

} // namespace camerafind

bool __fastcall hkSphereVisible(void* camera, void* edxUnused, const float* sphere)
{
    const bool visible = g_origSphereVisible(camera, edxUnused, sphere);
    if (!CameraRigHook_IsVrActive())
        return visible;
    // This test runs well under once a frame - 147 to 266 calls per FIVE
    // seconds, measured 2026-09-17 - so it is not what removes the scenery, and
    // widening the planes from in here barely ran at all. What it is good for
    // is handing us a live camera: the planes it tests against are the ones
    // every other culling routine will be testing against too, so this is where
    // the hunt for their writer starts.
    g_lastCamera.store(camera, std::memory_order_relaxed);
    if (CameraRigHook_InScriptedCamera() && camera) {
        __try {
            WidenFrustum(camera, kPlanePushOut);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
        }
    }
    InterlockedIncrement(&g_calls);
    if (!visible)
        InterlockedIncrement(&g_wouldCull);
    return true;
}

bool __fastcall hkSCameraSphereVisible(void* sCam, void* edxUnused, int viewportIdx, const float* pos, float radius)
{
    if (CameraRigHook_IsVrActive()) {
#if RE5VR_DIAGNOSTICS
        const bool visible = g_origSCameraSphereVisible(sCam, edxUnused, viewportIdx, pos, radius);
        InterlockedIncrement(&g_calls);
        if (!visible)
            InterlockedIncrement(&g_wouldCull);
#endif
        return true;
    }
    return g_origSCameraSphereVisible(sCam, edxUnused, viewportIdx, pos, radius);
}

bool __fastcall hkSCameraAABBVisible(void* sCam, void* edxUnused, int viewportIdx, const void* aabb)
{
    if (CameraRigHook_IsVrActive()) {
#if RE5VR_DIAGNOSTICS
        const bool visible = g_origSCameraAABBVisible(sCam, edxUnused, viewportIdx, aabb);
        InterlockedIncrement(&g_calls);
        if (!visible)
            InterlockedIncrement(&g_wouldCull);
#endif
        return true;
    }
    return g_origSCameraAABBVisible(sCam, edxUnused, viewportIdx, aabb);
}

// ---- Widening the planes where they are built (2026-09-17) --------------
// The F7 watchpoint caught exe+437793 writing the planes, inside a routine that
// builds all six from the camera's corners:
//
//   00837773: call  006E5BC0            ; plane from points
//   0083778B: movss [esi+000000E0h],xmm0 ; ...and out it goes, esi = the camera
//   ...       five more, the same shape
//   00837C08: movss [esi+0000013Ch],xmm3 ; the last one
//   00837C10: pop   esi                  ; <- hooked here: all six are written
//   00837C14: ret   4                    ;    and esi still holds the camera
//
// This runs every frame for every camera, which is what the sphere test does
// not, so widening here reaches every culling test in the game rather than the
// one rare consumer.
void* g_frustumTrampoline = nullptr;
bool g_frustumHooked = false;

void* g_sCameraViewportsTrampoline = nullptr;
bool g_sCameraViewportsHooked = false;

void* g_sRenderMatricesTrampoline = nullptr;
bool g_sRenderMatricesHooked = false;

void* g_shadowRecvTrampoline = nullptr;
bool g_shadowRecvHooked = false;

volatile LONG g_widened = 0;
volatile LONG g_frustumBuilds = 0;

extern "C" void __cdecl FrustumBuilt(void* camera)
{
    if (!camera || !CameraRigHook_IsVrActive())
        return;
    void* mainCam = camerafind::g_mainCamera.load(std::memory_order_relaxed);
    if (mainCam && camera != mainCam)
        return;
    InterlockedIncrement(&g_frustumBuilds);
    float delta[3] = {};
    StereoTest_EyeOffset(delta);
    const float by = kPlanePushOut;
    __try {
        const float* firstPlane = reinterpret_cast<const float*>(static_cast<const unsigned char*>(camera) + kOffFrustumPlanes[0]);
        if (firstPlane[3] <= 1e7f)
            MoveAndWidenFrustum(camera, delta, by);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return;
    }
    InterlockedIncrement(&g_widened);
}

typedef void(__cdecl* CallFrustumBuilt_t)(void*);
CallFrustumBuilt_t g_callFrustumBuilt = &FrustumBuilt;

__declspec(naked) void FrustumBuiltHook_Stub()
{
    __asm {
        pushad
        pushfd
        push esi
        call g_callFrustumBuilt
        add esp, 4
        popfd
        popad
        jmp g_frustumTrampoline
    }
}

// ---- System 2: sCamera Viewport Frustum (sCamera::UpdateViewports tail at exe+0x041F8C) ----
// sCamera (*(uintptr_t*)(base + 0xE3457C)) stores up to 8 viewports of stride 0x5E0.
// Each viewport has its uCamera* at +0x34 and 6 frustum planes at +0x60 .. +0xBC.
extern "C" void __cdecl SCameraViewportsBuilt()
{
    if (!CameraRigHook_IsVrActive())
        return;
    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    if (!base)
        return;
    void* mainCam = camerafind::g_mainCamera.load(std::memory_order_relaxed);
    float delta[3] = {};
    StereoTest_EyeOffset(delta);
    __try {
        unsigned char* sCam = *reinterpret_cast<unsigned char**>(base + 0xE3457C);
        if (!sCam)
            return;
        for (int i = 0; i < 8; ++i) {
            unsigned char* vp = sCam + i * 0x5E0;
            void* vpCam = *reinterpret_cast<void**>(vp + 0x34);
            if (vpCam != nullptr && (i == 0 || !mainCam || vpCam == mainCam)) {
                MoveAndWidenPlanes(reinterpret_cast<float(*)[4]>(vp + 0x60), delta, kPlanePushOut);
                InterlockedIncrement(&g_widened);
            }
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
}

typedef void(__cdecl* CallSCameraViewportsBuilt_t)();
CallSCameraViewportsBuilt_t g_callSCameraViewportsBuilt = &SCameraViewportsBuilt;

__declspec(naked) void SCameraViewportsBuiltHook_Stub()
{
    __asm {
        pushad
        pushfd
        call g_callSCameraViewportsBuilt
        popfd
        popad
        jmp g_sCameraViewportsTrampoline
    }
}

// ---- System 3: sRender Submesh/Skybox Frustum & LOD Scale (sRender::SetCameraMatrices tail at exe+0x1F2C72) ----
// At 0x005F2C72 (exe+0x1F2C72), `ebx` holds the render context (`this`), and `*(void**)(ebx + 8)` is `renderView`.
//   1. `renderView + 0x180 .. +0x1DC` holds the 6 submesh/skybox frustum planes tested by `sRender::CullSubmesh` (0x00591FA0).
//   2. `renderView + 0x1F0` holds `mLodScale = 1.0f / (sRender->mBaseLodDist * Proj._22)`.
//      In all 12 model draw passes, `quantizedDepth = -(int)(z_view * mLodScale)` is compared against
//      `[mesh + 0xF0]` (LOD0 -> LOD1) and `[mesh + 0xF4]` (LOD1 -> LOD2).
//      Because VR's wider FOV shrinks `Proj._22 = cot(fovY / 2)`, `mLodScale` was inflated ~3x-6.7x,
//      causing models to drop to low-poly LODs too close!
//      Overriding `mLodScale` with an effective `Proj._22` of 10.0f keeps `quantizedDepth` monotonic for draw sorting
//      while pushing high-poly LOD0 ~4x further out than flat-screen vanilla RE5.
extern "C" void __cdecl RenderViewBuilt(void* renderCtx)
{
    if (!renderCtx || !CameraRigHook_IsVrActive() || StereoTest_IsInTheatre())
        return;
    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    float delta[3] = {};
    StereoTest_EyeOffset(delta);
    __try {
        unsigned char* renderView = *reinterpret_cast<unsigned char**>(static_cast<unsigned char*>(renderCtx) + 8);
        if (!renderView)
            return;

        // Only widen frustum planes on main scene view (viewType == 1).
        // ShadowCast (8) and ShadowBlock (0x80) keep tight light frustums, while receiving the
        // main-scene mLodScale override so shadow casters draw at crisp LOD 0 matching receivers.
        const unsigned char viewType = *reinterpret_cast<unsigned char*>(renderView + 0x1FC);
        const bool isMainScene = (viewType == 1);
        const bool isShadowCaster = (viewType == 8 || viewType == 0x80);
        if (!isMainScene && !isShadowCaster)
            return;

        // 1. Widen all 6 sRender submesh/skybox frustum planes at renderView + 0x180 for main scene only
        if (isMainScene) {
            MoveAndWidenPlanes(reinterpret_cast<float(*)[4]>(renderView + 0x180), delta, kPlanePushOut);
            InterlockedIncrement(&g_widened);
        }

        // 2. Keep LOD0 consistent across main scene and shadow casters (0x595AD0 / 0x597220)
        unsigned char* sRender = base ? *reinterpret_cast<unsigned char**>(base + 0xE345D4) : nullptr;
        if (sRender) {
            *reinterpret_cast<int*>(sRender + 0x17550) = 0; // force mLodOffset = 0 (highest quality LOD table)
        }
        float* pLodScale = reinterpret_cast<float*>(renderView + 0x1F0);
        float vrLodScale = 0.0f;
        if (ComputeLodScaleFromSRender(base, kVrMainEffectiveProj22, &vrLodScale)) {
            *pLodScale = vrLodScale;
        } else if (*pLodScale > 0.0f && *pLodScale < 1e6f) {
            *pLodScale *= 0.08f;
            vrLodScale = *pLodScale;
        }
        if (isMainScene && vrLodScale > 0.0f && vrLodScale < 1e6f) {
            g_lastVrMainLodScale.store(vrLodScale, std::memory_order_relaxed);
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
}

typedef void(__cdecl* CallRenderViewBuilt_t)(void*);
CallRenderViewBuilt_t g_callRenderViewBuilt = &RenderViewBuilt;

__declspec(naked) void RenderViewBuiltHook_Stub()
{
    __asm {
        pushad
        pushfd
        push ebx
        call g_callRenderViewBuilt
        add esp, 4
        popfd
        popad
        jmp g_sRenderMatricesTrampoline
    }
}

extern "C" void __cdecl ShadowRecvPrepared(void* renderCtx)
{
    if (!renderCtx || !CameraRigHook_IsVrActive() || StereoTest_IsInTheatre())
        return;
    const uintptr_t base = g_exeBase ? g_exeBase : reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    __try {
        unsigned char* renderView = *reinterpret_cast<unsigned char**>(static_cast<unsigned char*>(renderCtx) + 8);
        if (!renderView)
            return;

        // Restore VR main-scene mLodScale before DrawShadowRecv (viewType == 4) runs so shadow
        // receiver meshes use the exact same LOD 0 geometry as Z-prepass, eliminating black
        // LOD-mismatch Z-fighting triangles across floors, walls, and characters.
        float vrLodScale = 0.0f;
        if (!ComputeLodScaleFromSRender(base, kVrMainEffectiveProj22, &vrLodScale)) {
            vrLodScale = g_lastVrMainLodScale.load(std::memory_order_relaxed);
            if (!(vrLodScale > 0.0f && vrLodScale < 1e6f))
                vrLodScale = 1.0f / (0.5f * kVrMainEffectiveProj22);
        }
        *reinterpret_cast<float*>(renderView + 0x1F0) = vrLodScale;

        // Pad the 6 shadow-receiver planes by 1.2m around the Cascade 0 view
        // so floor directly below Chris stays covered without drawing 3m outside Cascade 0 UVs.
        ExpandPlanesInPlace(reinterpret_cast<float(*)[4]>(renderView + 0x180), 120.0f);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
}

typedef void(__cdecl* CallShadowRecvPrepared_t)(void*);
CallShadowRecvPrepared_t g_callShadowRecvPrepared = &ShadowRecvPrepared;

__declspec(naked) void ShadowRecvPreparedHook_Stub()
{
    __asm {
        pushad
        pushfd
        push dword ptr [ebp + 0x0C]
        call g_callShadowRecvPrepared
        add esp, 4
        popfd
        popad
        jmp g_shadowRecvTrampoline
    }
}

} // namespace

void CullingPatch_NoteMainCamera(void* camera)
{
    camerafind::g_mainCamera.store(camera, std::memory_order_relaxed);
}

void CullingPatch_Install()
{
    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    g_exeBase = base;
    void* target = reinterpret_cast<void*>(base + kOffSphereVisible);

    // push ebp / mov ebp,esp / and esp,-16 / mov eax,[ebp+8]
    static const unsigned char kPrologue[] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x8B, 0x45, 0x08 };
    if (std::memcmp(target, kPrologue, sizeof(kPrologue)) != 0) {
        Log_Printf("CullingPatch_Install: sphere-test prologue doesn't match - not hooking (different game build?)");
        return;
    }
    MH_STATUS st = MH_CreateHook(target, reinterpret_cast<void*>(&hkSphereVisible),
        reinterpret_cast<void**>(&g_origSphereVisible));
    if (st != MH_OK && st != MH_ERROR_ALREADY_CREATED) {
        Log_Printf("CullingPatch_Install: MH_CreateHook failed -> %d", static_cast<int>(st));
        return;
    }
    const auto enableHook = [](void* hTarget) -> MH_STATUS {
        return Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(hTarget) : MH_EnableHook(hTarget);
    };
    st = enableHook(target);
    Log_Printf("CullingPatch_Install: frustum sphere-test hook enabled -> %d (target=%p), active while VR is on",
        static_cast<int>(st), target);

    // pop esi / mov esp,ebp / pop ebp / ret 4, immediately after the sixth
    // plane is stored. Checked before hooking, because five of these bytes get
    // replaced and being wrong about them is a crash rather than a bug.
    void* frustumEnd = reinterpret_cast<void*>(base + 0x437C10);
    static const unsigned char kTail[] = { 0x5E, 0x8B, 0xE5, 0x5D, 0xC2, 0x04, 0x00 };
    if (std::memcmp(frustumEnd, kTail, sizeof(kTail)) != 0) {
        Log_Printf("CullingPatch_Install: the frustum builder's tail doesn't match - not hooking it");
        return;
    }
    MH_STATUS fst = MH_CreateHook(frustumEnd, reinterpret_cast<void*>(&FrustumBuiltHook_Stub), &g_frustumTrampoline);
    if (fst == MH_OK || fst == MH_ERROR_ALREADY_CREATED)
        fst = enableHook(frustumEnd);
    g_frustumHooked = fst == MH_OK;
    Log_Printf("CullingPatch_Install: frustum builder hook at exe+437C10 -> %s (%d)",
        g_frustumHooked ? "OK" : "FAILED", static_cast<int>(fst));

    // sCamera::IsSphereVisible (exe+0x042190) & sCamera::IsAABBVisible (exe+0x042300)
    void* sCamSphere = reinterpret_cast<void*>(base + kOffSCameraSphereVisible);
    static const unsigned char kSCamSpherePrologue[] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x08 };
    if (std::memcmp(sCamSphere, kSCamSpherePrologue, sizeof(kSCamSpherePrologue)) == 0) {
        MH_STATUS sst = MH_CreateHook(sCamSphere, reinterpret_cast<void*>(&hkSCameraSphereVisible),
            reinterpret_cast<void**>(&g_origSCameraSphereVisible));
        if (sst == MH_OK || sst == MH_ERROR_ALREADY_CREATED)
            sst = enableHook(sCamSphere);
        Log_Printf("CullingPatch_Install: sCamera::IsSphereVisible hook at exe+42190 -> %d", static_cast<int>(sst));
    }

    void* sCamAABB = reinterpret_cast<void*>(base + kOffSCameraAABBVisible);
    static const unsigned char kSCamAABBPrologue[] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x28 };
    if (std::memcmp(sCamAABB, kSCamAABBPrologue, sizeof(kSCamAABBPrologue)) == 0) {
        MH_STATUS ast = MH_CreateHook(sCamAABB, reinterpret_cast<void*>(&hkSCameraAABBVisible),
            reinterpret_cast<void**>(&g_origSCameraAABBVisible));
        if (ast == MH_OK || ast == MH_ERROR_ALREADY_CREATED)
            ast = enableHook(sCamAABB);
        Log_Printf("CullingPatch_Install: sCamera::IsAABBVisible hook at exe+42300 -> %d", static_cast<int>(ast));
    }

    // sCamera::UpdateViewports tail at exe+0x041F8C: pop edi / pop esi / pop ebx / mov esp,ebp / pop ebp / ret
    void* sCamVpEnd = reinterpret_cast<void*>(base + kOffSCameraUpdateViewportsTail);
    static const unsigned char kSCamVpTail[] = { 0x5F, 0x5E, 0x5B, 0x8B, 0xE5, 0x5D, 0xC3 };
    if (std::memcmp(sCamVpEnd, kSCamVpTail, sizeof(kSCamVpTail)) == 0) {
        MH_STATUS vst = MH_CreateHook(sCamVpEnd, reinterpret_cast<void*>(&SCameraViewportsBuiltHook_Stub),
            &g_sCameraViewportsTrampoline);
        if (vst == MH_OK || vst == MH_ERROR_ALREADY_CREATED)
            vst = enableHook(sCamVpEnd);
        g_sCameraViewportsHooked = vst == MH_OK;
        Log_Printf("CullingPatch_Install: sCamera::UpdateViewports hook at exe+41F8C -> %s (%d)",
            g_sCameraViewportsHooked ? "OK" : "FAILED", static_cast<int>(vst));
    } else {
        Log_Printf("CullingPatch_Install: sCamera::UpdateViewports tail at exe+41F8C doesn't match");
    }

    // sRender::SetCameraMatrices tail at exe+0x1F2C72: pop edi / pop esi / pop ebx / mov esp,ebp / pop ebp / ret 0Ch
    void* sRenderEnd = reinterpret_cast<void*>(base + kOffSRenderSetCameraMatricesTail);
    static const unsigned char kSRenderTail[] = { 0x5F, 0x5E, 0x5B, 0x8B, 0xE5, 0x5D, 0xC2, 0x0C, 0x00 };
    if (std::memcmp(sRenderEnd, kSRenderTail, sizeof(kSRenderTail)) == 0) {
        MH_STATUS rst = MH_CreateHook(sRenderEnd, reinterpret_cast<void*>(&RenderViewBuiltHook_Stub),
            &g_sRenderMatricesTrampoline);
        if (rst == MH_OK || rst == MH_ERROR_ALREADY_CREATED)
            rst = enableHook(sRenderEnd);
        g_sRenderMatricesHooked = rst == MH_OK;
        Log_Printf("CullingPatch_Install: sRender::SetCameraMatrices hook at exe+1F2C72 (submesh/sky frustum + LOD fix) -> %s (%d)",
            g_sRenderMatricesHooked ? "OK" : "FAILED", static_cast<int>(rst));
    } else {
        Log_Printf("CullingPatch_Install: sRender::SetCameraMatrices tail at exe+1F2C72 doesn't match");
    }

    // uBioModel::CullFrustum (exe+0x430DA0): keep player, character & NPC meshes/shadows from culling in VR
    g_playerVtable0 = base + kOffPlayerVtable0;
    void* bioCullTarget = reinterpret_cast<void*>(base + kOffBioModelCullFrustum);
    static const unsigned char kBioCullPrologue[] = {
        0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x24, 0x8B, 0xD1
    };
    if (std::memcmp(bioCullTarget, kBioCullPrologue, sizeof(kBioCullPrologue)) == 0) {
        MH_STATUS bst = MH_CreateHook(bioCullTarget, reinterpret_cast<void*>(&hkBioModelCullFrustum),
            reinterpret_cast<void**>(&g_origBioModelCullFrustum));
        if (bst == MH_OK || bst == MH_ERROR_ALREADY_CREATED)
            bst = enableHook(bioCullTarget);
        Log_Printf("CullingPatch_Install: uBioModel::CullFrustum hook at exe+430DA0 -> %d", static_cast<int>(bst));
    } else {
        Log_Printf("CullingPatch_Install: uBioModel::CullFrustum prologue at exe+430DA0 doesn't match");
    }

    // uShadow::draw (exe+0x22D230): set clean shadow-cascade mLodScale before cascade splits compute
    void* shadowDrawTarget = reinterpret_cast<void*>(base + kOffShadowDraw);
    static const unsigned char kShadowDrawPrologue[] = {
        0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF8, 0x83, 0xEC, 0x0C, 0x53, 0x56
    };
    if (std::memcmp(shadowDrawTarget, kShadowDrawPrologue, sizeof(kShadowDrawPrologue)) == 0) {
        MH_STATUS sst = MH_CreateHook(shadowDrawTarget, reinterpret_cast<void*>(&hkShadowDraw),
            reinterpret_cast<void**>(&g_origShadowDraw));
        if (sst == MH_OK || sst == MH_ERROR_ALREADY_CREATED)
            sst = enableHook(shadowDrawTarget);
        Log_Printf("CullingPatch_Install: uShadow::draw hook at exe+22D230 -> %d", static_cast<int>(sst));
    } else {
        Log_Printf("CullingPatch_Install: uShadow::draw prologue at exe+22D230 doesn't match");
    }

    // uShadow::RenderShadowMap pre-draw boundary (exe+0x237E51): restore LOD0 mLodScale & pad planes 3m
    void* shadowRecvTarget = reinterpret_cast<void*>(base + kOffShadowRecvPrepared);
    static const unsigned char kShadowRecvBytes[] = {
        0x83, 0xBB, 0x94, 0x01, 0x00, 0x00, 0x00
    };
    if (std::memcmp(shadowRecvTarget, kShadowRecvBytes, sizeof(kShadowRecvBytes)) == 0) {
        MH_STATUS srt = MH_CreateHook(shadowRecvTarget, reinterpret_cast<void*>(&ShadowRecvPreparedHook_Stub),
            &g_shadowRecvTrampoline);
        if (srt == MH_OK || srt == MH_ERROR_ALREADY_CREATED)
            srt = enableHook(shadowRecvTarget);
        g_shadowRecvHooked = (srt == MH_OK);
        Log_Printf("CullingPatch_Install: uShadow::RenderShadowMap hook at exe+237E51 -> %s (%d)",
            g_shadowRecvHooked ? "OK" : "FAILED", static_cast<int>(srt));
    } else {
        Log_Printf("CullingPatch_Install: uShadow::RenderShadowMap bytes at exe+237E51 don't match");
    }

    // cCamera::GetProjectionMatrix (exe+0x435C50): clamp dynamic wide-FOV to steady shadow cascade FOV
    void* getProjTarget = reinterpret_cast<void*>(base + kOffCameraGetProjectionMatrix);
    static const unsigned char kGetProjPrologue[] = {
        0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0xD9, 0x41, 0x20, 0xF3, 0x0F, 0x10, 0x41, 0x24
    };
    if (std::memcmp(getProjTarget, kGetProjPrologue, sizeof(kGetProjPrologue)) == 0) {
        MH_STATUS gpt = MH_CreateHook(getProjTarget, reinterpret_cast<void*>(&hkCameraGetProjectionMatrix),
            reinterpret_cast<void**>(&g_origCameraGetProj));
        if (gpt == MH_OK || gpt == MH_ERROR_ALREADY_CREATED)
            gpt = enableHook(getProjTarget);
        Log_Printf("CullingPatch_Install: cCamera::GetProjectionMatrix shadow-FOV hook at exe+435C50 -> %d",
            static_cast<int>(gpt));
    } else {
        Log_Printf("CullingPatch_Install: cCamera::GetProjectionMatrix prologue at exe+435C50 doesn't match");
    }

    // uShadow::setSize (exe+0x23C8A0): upgrade HIGH 1024x1024 shadow maps to 2048x2048
    void* setSizeTarget = reinterpret_cast<void*>(base + kOffShadowSetSize);
    static const unsigned char kSetSizePrologue[] = {
        0x51, 0x8B, 0x44, 0x24, 0x08, 0x83, 0xC0, 0x0F, 0x56, 0x8B, 0xF1, 0x83, 0xE0, 0xF0, 0x39, 0x86
    };
    if (std::memcmp(setSizeTarget, kSetSizePrologue, sizeof(kSetSizePrologue)) == 0) {
        MH_STATUS ssz = MH_CreateHook(setSizeTarget, reinterpret_cast<void*>(&hkShadowSetSize),
            reinterpret_cast<void**>(&g_origShadowSetSize));
        if (ssz == MH_OK || ssz == MH_ERROR_ALREADY_CREATED)
            ssz = enableHook(setSizeTarget);
        Log_Printf("CullingPatch_Install: uShadow::setSize 2K upgrade hook at exe+23C8A0 -> %d",
            static_cast<int>(ssz));
    } else {
        Log_Printf("CullingPatch_Install: uShadow::setSize prologue at exe+23C8A0 doesn't match");
    }

    // Targeted shadow-cascade mLodScale divss hooks: avoids mutating shared renderView + 0x1F0 in place
    void* m1LodTarget = reinterpret_cast<void*>(base + kOffShadowMode1LodDiv);
    static const unsigned char kShadowMode1LodBytes[] = { 0xF3, 0x0F, 0x5E, 0x88, 0xF0, 0x01, 0x00, 0x00 };
    bool m1LodOk = false;
    if (std::memcmp(m1LodTarget, kShadowMode1LodBytes, sizeof(kShadowMode1LodBytes)) == 0) {
        g_shadowMode1LodResume = reinterpret_cast<void*>(base + 0x22D3B0);
        MH_STATUS m1t = MH_CreateHook(m1LodTarget, reinterpret_cast<void*>(&ShadowMode1LodDiv_Stub),
            &g_shadowMode1LodTrampoline);
        if (m1t == MH_OK || m1t == MH_ERROR_ALREADY_CREATED)
            m1t = enableHook(m1LodTarget);
        m1LodOk = (m1t == MH_OK);
        Log_Printf("CullingPatch_Install: shadow mode 1 mLodScale divss hook at exe+22D3A8 -> %s (%d)",
            m1LodOk ? "OK" : "FAILED", static_cast<int>(m1t));
    } else {
        Log_Printf("CullingPatch_Install: shadow mode 1 mLodScale bytes at exe+22D3A8 don't match");
    }

    void* m0LodTarget = reinterpret_cast<void*>(base + kOffShadowMode0LodDiv);
    static const unsigned char kShadowMode0LodBytes[] = { 0xF3, 0x0F, 0x5E, 0x80, 0xF0, 0x01, 0x00, 0x00 };
    bool m0LodOk = false;
    if (std::memcmp(m0LodTarget, kShadowMode0LodBytes, sizeof(kShadowMode0LodBytes)) == 0) {
        g_shadowMode0LodResume = reinterpret_cast<void*>(base + 0x22EA19);
        MH_STATUS m0t = MH_CreateHook(m0LodTarget, reinterpret_cast<void*>(&ShadowMode0LodDiv_Stub),
            &g_shadowMode0LodTrampoline);
        if (m0t == MH_OK || m0t == MH_ERROR_ALREADY_CREATED)
            m0t = enableHook(m0LodTarget);
        m0LodOk = (m0t == MH_OK);
        Log_Printf("CullingPatch_Install: shadow mode 0 mLodScale divss hook at exe+22EA11 -> %s (%d)",
            m0LodOk ? "OK" : "FAILED", static_cast<int>(m0t));
    } else {
        Log_Printf("CullingPatch_Install: shadow mode 0 mLodScale bytes at exe+22EA11 don't match");
    }

    g_shadowLodDivHooksOk = m1LodOk && m0LodOk;
}

void CullingPatch_FindPlaneWriter()
{
    // Re-armable, whether or not the last window caught anything (2026-09-17).
    // It used to rearm only when there was a hit to report, so the run that
    // found NOTHING - the interesting one - left it stuck: the next two F7
    // presses during the same cutscene did nothing at all. Rearm is safe while
    // a window is still open; it refuses on its own.
    AimFinder_Rearm();
    static bool s_armed = false;
    s_armed = false;
    void* camera = g_lastCamera.load(std::memory_order_relaxed);
    if (!camera) {
        static unsigned long long s_saidMs = 0;
        const unsigned long long now = GetTickCount64();
        if (now - s_saidMs > 3000) {
            s_saidMs = now;
            Log_Printf("CullingPatch: no camera seen yet - the sphere test has to run once before its planes can be "
                       "watched");
        }
        return;
    }
    s_armed = true;
    // The first plane's normal. Whatever writes it builds all six.
    AimFinder_Start(static_cast<unsigned char*>(camera) + kOffFrustumPlanes[0], "the camera's frustum planes (+0xE0)");
}

// WHO MOVES THE CAMERA IN A MELEE (2026-09-26).
//
// In ordinary play nothing does, because ApplyOverride zeroes the rig's
// distances every frame and the camera collapses onto the character. A stomp
// does not go through those rigs, so nothing gets zeroed and the camera leaves
// - and every symptom we have been chasing, the checkerboard and the stairs
// jump and the disorientation, is us compensating for that from outside.
//
// We now know where the camera keeps its position, so the question "what moves
// it" is answerable rather than guessable: watch the field and let the
// hardware name the writer. Whatever that turns out to be is the melee's
// equivalent of ApplyOverride, and gets the same treatment.
void CullingPatch_FindCameraWriter()
{
    AimFinder_Rearm();
    void* camera = camerafind::g_mainCamera.load(std::memory_order_relaxed);
    if (!camera || !camerafind::g_settled || camerafind::g_candCount <= 0) {
        Log_Printf("CullingPatch: the camera's position has not been found yet - walk around for a few seconds "
                   "first, the log says when it settles");
        return;
    }
    constexpr int kTheSource = 0x3B0;
    int off = -1;
    for (int i = 0; i < camerafind::g_candCount; ++i)
        if (camerafind::g_cand[i] == kTheSource)
            off = kTheSource;
    if (off < 0) {
        off = camerafind::g_cand[camerafind::g_candCount - 1];
    }
    static char what[96];
    sprintf_s(what, "the main camera's position (+%X)", off);
    AimFinder_Start(static_cast<unsigned char*>(camera) + off, what);
}

void WatchThePipeline()
{
    void* camera = camerafind::g_mainCamera.load(std::memory_order_relaxed);
    if (!camera || !camerafind::g_settled)
        return;
    float man[3];
    if (!CameraRigHook_GetPlayerWorldPos(man))
        return;

    auto* bytes = static_cast<unsigned char*>(camera);
    float at[4][3];
    __try {
        for (int i = 0; i < 4 && i < camerafind::g_candCount; ++i)
            std::memcpy(at[i], bytes + camerafind::g_cand[i], sizeof(at[i]));
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return;
    }
    if (camerafind::g_candCount < 4)
        return;

    float away[4], flat[4], up[4];
    for (int i = 0; i < 4; ++i) {
        const float dx = at[i][0] - man[0], dy = at[i][1] - man[1], dz = at[i][2] - man[2];
        away[i] = std::sqrt(dx * dx + dy * dy + dz * dz);
        flat[i] = std::sqrt(dx * dx + dz * dz);
        up[i] = dy;
    }
    float worst = 0.0f;
    for (int i = 0; i < 4; ++i)
        if (away[i] > worst)
            worst = away[i];
    float worstFlat = 0.0f;
    for (int i = 0; i < 4; ++i)
        if (flat[i] > worstFlat)
            worstFlat = flat[i];
    if (worstFlat < 45.0f)
        return;

    static unsigned long long s_saidAt = 0;
    const unsigned long long nowMs = GetTickCount64();
    if (nowMs - s_saidAt < 100)
        return;
    s_saidAt = nowMs;
    Log_Printf("CamPipe: +%X is %.0f out sideways and %.0f up, +%X is %.0f/%.0f, +%X is %.0f/%.0f, +%X is "
               "%.0f/%.0f",
        camerafind::g_cand[0], flat[0], up[0], camerafind::g_cand[1], flat[1], up[1], camerafind::g_cand[2],
        flat[2], up[2], camerafind::g_cand[3], flat[3], up[3]);
    (void)worst;
    (void)away;
}

void CullingPatch_OnEndScene()
{
    if (!CameraRigHook_IsVrActive() || StereoTest_IsInTheatre())
        g_shadowLodOverrideActive = 0;
    WatchThePipeline();
    {
        static bool s_wasDown = false;
        const bool down = (GetAsyncKeyState(VK_F7) & 0x8000) != 0;
        if (down && !s_wasDown) {
            Log_Printf("CullingPatch: F7 - arming the frustum plane watchpoint now");
            CullingPatch_FindPlaneWriter();
        }
        s_wasDown = down;
    }
    {
        static bool s_wasF8 = false;
        const bool down = (GetAsyncKeyState(VK_F8) & 0x8000) != 0;
        if (down && !s_wasF8) {
            Log_Printf("CullingPatch: F8 - watching the camera's own position for the next 4 seconds. Trigger the "
                       "vault or the melee NOW.");
            CullingPatch_FindCameraWriter();
        }
        s_wasF8 = down;
    }
    if (XrInput_GetSettings().findCullPlanes)
        CullingPatch_FindPlaneWriter();
    const unsigned long long now = GetTickCount64();
    if (now - g_lastReportMs < 5000)
        return;
    g_lastReportMs = now;
    const LONG calls = InterlockedExchange(&g_calls, 0);
    const LONG culls = InterlockedExchange(&g_wouldCull, 0);
    const LONG builds = InterlockedExchange(&g_frustumBuilds, 0);
    const LONG widened = InterlockedExchange(&g_widened, 0);
    if (calls || builds || widened)
        Log_Printf("CullingPatch: last 5 s - %ld sphere/box test(s), %ld would have been culled, all drawn; frustums "
                   "built %ld time(s) and widened %ld time(s)",
            calls, culls, builds, widened);
}
