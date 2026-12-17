#include "hud_shaders.h"
#include "../hooks/d3d9_hooks.h"
#include "../util/log.h"

#include <MinHook.h>
#include <windows.h>

#include <atomic>
#include <vector>

// ---- Which shaders are the HUD (2026-09-13) -----------------------------
// The HUD draws through a shader that ignores c0-c3, so stereo mistook it for
// the 3D scene and cut it in half per eye; drawing those draws through a
// per-eye viewport instead fixes the HUD, the inventory, the pause screen and
// most menus (stereo_test.cpp, DrawHudPerEye). What was missing was knowing
// WHICH draws, without the developer K capture.
//
// Shader pointers change every launch; their bytecode does not. The K capture
// (hud_probe.cpp) logged FNV-1a hashes of the bytecode for the shader pairs
// that vanish when the HUD is switched off. Those hashes are listed below.
// Each shader is hashed exactly once, when the game CREATES it, and tagged if
// it matches - so a draw only costs two pointer comparisons, and a pointer
// that is freed and reused for a different shader is re-tagged correctly,
// because creating that shader runs the check again.
//
// Measured 2026-09-13 (one session, then confirmed working by pointer): the
// main HUD is vs 18A5AA2B + ps 781175EA (16 draws -> 0 with the HUD off); a
// second HUD vertex shader 1D73ACCB shares that pixel shader (5 -> 2). If a
// future capture finds more 2D shaders - menu layers, say - they go here.

namespace {

constexpr unsigned long kPure2dHudVsHash = 0x18A5AA2Bul;
constexpr unsigned long kLaserSpriteVertexShaderHash = 0x1D73ACCBul;
constexpr unsigned long kOrigHudPsHash = 0x781175EAul;
constexpr unsigned long kPure2dHudPsHashes[] = {
    0x781175EAul, // Linear-sampled textured 2D UI
    0x6B8CE500ul, // Untextured solid-color / gradient 2D quads (menu highlights & bars)
    0x164000A0ul, // Point-sampled textured 2D UI
    0xC172A7E0ul, // Brightness-scaled linear textured 2D UI (glowing highlights)
    0x51F48ABEul, // Brightness-scaled point textured 2D UI
};

// Pixel shaders extracted from RE5's nativePC_MT\system\shader.arc (XfPrim + XfFilter)
// responsible for screen-space refraction / heat mirage, DOF depth blur, volume-noise haze,
// and radial/fisheye distortion — excluding water shaders, HUD, bloom, and color grading.
constexpr unsigned long kHazeRefractPsHashes[] = {
    // XfPrim screen-refraction / heat-shimmer shaders (XfPrimSceneSampler)
    0x63D80C44ul, 0x4D9FB3C3ul, 0x371C4642ul, 0x89F3F5C1ul,
    0x9088A9B6ul, 0xF76201C5ul, 0x7FC056B9ul, 0xF93F22E8ul,
    0xE6511618ul, 0xBFC301D3ul, 0x87E6EF70ul, 0xDAFC78CFul,
    0x2FD99936ul, 0xCE22B019ul, 0x17B34720ul, 0x076CEF50ul,
    // XfFilter DOF depth-blur shaders (gXfCoCScale / gXfFarBlurLimit / gXfNearBlurLimit)
    0x2002A3D4ul, 0xD9AFE1C1ul, 0x53A3E203ul, 0x265A6A09ul, 0x599D28CFul, 0x80E75853ul,
    // XfFilter VolumeNoise / NoiseFog / Haze shaders (VolumeSampler / gXfNoiseScale)
    0x46854E02ul, 0x1EF1DD3Dul, 0x57D8BE21ul, 0xB0F7226Dul, 0xE9CCCAE9ul, 0x8D1F68AFul, 0xD828477Ful,
    // XfFilter FishEye / Radial blur distortion shaders
    0x5A857C46ul, 0xA91AEECBul, 0xAD3C12B6ul, 0xE50BC4ACul,
};

struct TaggedShaderHash {
    void* ptr = nullptr;
    unsigned long hash = 0;
};

constexpr size_t kIDirect3DDevice9_CreateVertexShader = 91;
constexpr size_t kIDirect3DDevice9_SetVertexShader = 92;
constexpr size_t kIDirect3DDevice9_CreatePixelShader = 106;
constexpr size_t kIDirect3DDevice9_SetPixelShader = 107;

std::vector<void*> g_pure2dVs, g_laserSpriteVs, g_pure2dPs, g_origHudPs;
std::vector<TaggedShaderHash> g_hazeRefractPs;
SRWLOCK g_lock = SRWLOCK_INIT; // shaders can be created off the render thread
std::atomic<bool> g_anyHudShaders{ false };
std::atomic<bool> g_anyHazeRefractPs{ false };
bool g_setShaderHooksOk = false;
void* g_boundVs = nullptr;
void* g_boundPs = nullptr;
bool g_boundVsIsPure2d = false;
bool g_boundVsIsLaserSprite = false;
bool g_boundPsIsPure2d = false;
bool g_boundPsIsOrigHud = false;
bool g_boundPsIsHazeRefract = false;
unsigned long g_boundPsHazeHash = 0;
unsigned g_vsSeen = 0, g_psSeen = 0;

// Same FNV-1a over GetFunction's bytes as the K capture, so the numbers agree.
template <typename Shader>
unsigned long HashShader(Shader* s)
{
    UINT size = 0;
    if (!s || FAILED(s->GetFunction(nullptr, &size)) || !size || size > (1u << 20))
        return 0;
    std::vector<BYTE> code(size);
    if (FAILED(s->GetFunction(code.data(), &size)))
        return 0;
    unsigned long h = 2166136261ul;
    for (BYTE b : code) {
        h ^= b;
        h *= 16777619ul;
    }
    return h;
}

bool IsListed(unsigned long hash, const unsigned long* list, size_t n)
{
    for (size_t i = 0; i < n; ++i)
        if (list[i] == hash)
            return true;
    return false;
}

// Tags or un-tags a freshly created shader pointer.
void Note(std::vector<void*>& set, void* shader, bool isHud)
{
    AcquireSRWLockExclusive(&g_lock);
    bool changed = false;
    for (size_t i = 0; i < set.size(); ++i) {
        if (set[i] == shader) {
            if (!isHud)
                set.erase(set.begin() + i); // pointer reused by a different shader
            changed = true;
            break;
        }
    }
    if (!changed && isHud)
        set.push_back(shader);
    g_anyHudShaders.store(
        (!g_pure2dVs.empty() && !g_pure2dPs.empty()) || (!g_laserSpriteVs.empty() && !g_origHudPs.empty()),
        std::memory_order_release);
    ReleaseSRWLockExclusive(&g_lock);
}

bool Contains(const std::vector<void*>& set, void* shader)
{
    for (void* p : set)
        if (p == shader)
            return true;
    return false;
}

void NoteHazeRefract(void* shader, unsigned long hash, bool isHaze)
{
    AcquireSRWLockExclusive(&g_lock);
    bool updated = false;
    for (size_t i = 0; i < g_hazeRefractPs.size(); ++i) {
        if (g_hazeRefractPs[i].ptr == shader) {
            if (!isHaze)
                g_hazeRefractPs.erase(g_hazeRefractPs.begin() + i);
            else
                g_hazeRefractPs[i].hash = hash;
            updated = true;
            break;
        }
    }
    if (!updated && isHaze)
        g_hazeRefractPs.push_back({ shader, hash });
    g_anyHazeRefractPs.store(!g_hazeRefractPs.empty(), std::memory_order_release);
    ReleaseSRWLockExclusive(&g_lock);
}

bool FindHazeRefractHash(void* shader, unsigned long* outHash)
{
    for (const TaggedShaderHash& entry : g_hazeRefractPs) {
        if (entry.ptr == shader) {
            if (outHash)
                *outHash = entry.hash;
            return true;
        }
    }
    if (outHash)
        *outHash = 0;
    return false;
}

typedef HRESULT(WINAPI* CreateVertexShader_t)(IDirect3DDevice9*, const DWORD*, IDirect3DVertexShader9**);
typedef HRESULT(WINAPI* CreatePixelShader_t)(IDirect3DDevice9*, const DWORD*, IDirect3DPixelShader9**);
typedef HRESULT(WINAPI* SetVertexShader_t)(IDirect3DDevice9*, IDirect3DVertexShader9*);
typedef HRESULT(WINAPI* SetPixelShader_t)(IDirect3DDevice9*, IDirect3DPixelShader9*);
CreateVertexShader_t oCreateVertexShader = nullptr;
CreatePixelShader_t oCreatePixelShader = nullptr;
SetVertexShader_t oSetVertexShader = nullptr;
SetPixelShader_t oSetPixelShader = nullptr;

HRESULT WINAPI hkSetVertexShader(IDirect3DDevice9* This, IDirect3DVertexShader9* pShader)
{
    if (static_cast<void*>(pShader) != g_boundVs) {
        g_boundVs = pShader;
        if (!pShader) {
            g_boundVsIsPure2d = false;
            g_boundVsIsLaserSprite = false;
        } else {
            AcquireSRWLockShared(&g_lock);
            g_boundVsIsPure2d = !g_pure2dVs.empty() && Contains(g_pure2dVs, pShader);
            g_boundVsIsLaserSprite = !g_laserSpriteVs.empty() && Contains(g_laserSpriteVs, pShader);
            ReleaseSRWLockShared(&g_lock);
        }
    }
    return oSetVertexShader(This, pShader);
}

HRESULT WINAPI hkSetPixelShader(IDirect3DDevice9* This, IDirect3DPixelShader9* pShader)
{
    if (static_cast<void*>(pShader) != g_boundPs) {
        g_boundPs = pShader;
        if (!pShader) {
            g_boundPsIsPure2d = false;
            g_boundPsIsOrigHud = false;
            g_boundPsIsHazeRefract = false;
            g_boundPsHazeHash = 0;
        } else {
            AcquireSRWLockShared(&g_lock);
            g_boundPsIsPure2d = !g_pure2dPs.empty() && Contains(g_pure2dPs, pShader);
            g_boundPsIsOrigHud = !g_origHudPs.empty() && Contains(g_origHudPs, pShader);
            g_boundPsIsHazeRefract = !g_hazeRefractPs.empty() && FindHazeRefractHash(pShader, &g_boundPsHazeHash);
            ReleaseSRWLockShared(&g_lock);
        }
    }
    return oSetPixelShader(This, pShader);
}

HRESULT WINAPI hkCreateVertexShader(IDirect3DDevice9* This, const DWORD* pFunction, IDirect3DVertexShader9** ppShader)
{
    const HRESULT hr = oCreateVertexShader(This, pFunction, ppShader);
    if (SUCCEEDED(hr) && ppShader && *ppShader) {
        ++g_vsSeen;
        const unsigned long h = HashShader(*ppShader);
        const bool pure2d = (h == kPure2dHudVsHash);
        const bool sprite = (h == kLaserSpriteVertexShaderHash);
        Note(g_pure2dVs, *ppShader, pure2d);
        Note(g_laserSpriteVs, *ppShader, sprite);
        if (pure2d || sprite)
            Log_Printf("HudShaders: HUD vertex shader recognised (hash %08lX) -> %p", h, *ppShader);
    }
    return hr;
}

HRESULT WINAPI hkCreatePixelShader(IDirect3DDevice9* This, const DWORD* pFunction, IDirect3DPixelShader9** ppShader)
{
    const HRESULT hr = oCreatePixelShader(This, pFunction, ppShader);
    if (SUCCEEDED(hr) && ppShader && *ppShader) {
        ++g_psSeen;
        const unsigned long h = HashShader(*ppShader);
        const bool pure2d = IsListed(h, kPure2dHudPsHashes, _countof(kPure2dHudPsHashes));
        const bool orig = (h == kOrigHudPsHash);
        const bool haze = IsListed(h, kHazeRefractPsHashes, _countof(kHazeRefractPsHashes));
        Note(g_pure2dPs, *ppShader, pure2d);
        Note(g_origHudPs, *ppShader, orig);
        NoteHazeRefract(*ppShader, h, haze);
        if (pure2d)
            Log_Printf("HudShaders: HUD pixel shader recognised (hash %08lX) -> %p", h, *ppShader);
        if (haze)
            Log_Printf("HudShaders: heat-haze/refraction pixel shader recognised (hash %08lX) -> %p", h, *ppShader);
    }
    return hr;
}

void* VTableEntry(void* pInterface, size_t index)
{
    return (*reinterpret_cast<void***>(pInterface))[index];
}

} // namespace

void HudShaders_Install(IDirect3DDevice9* device)
{
    const auto enableHook = [](void* target) -> MH_STATUS {
        return Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(target) : MH_EnableHook(target);
    };
    MH_STATUS st = MH_CreateHook(VTableEntry(device, kIDirect3DDevice9_CreateVertexShader),
        reinterpret_cast<void*>(&hkCreateVertexShader), reinterpret_cast<void**>(&oCreateVertexShader));
    if (st == MH_OK || st == MH_ERROR_ALREADY_CREATED)
        st = enableHook(VTableEntry(device, kIDirect3DDevice9_CreateVertexShader));
    Log_Printf("HudShaders_Install: CreateVertexShader hook -> %d", static_cast<int>(st));

    st = MH_CreateHook(VTableEntry(device, kIDirect3DDevice9_CreatePixelShader),
        reinterpret_cast<void*>(&hkCreatePixelShader), reinterpret_cast<void**>(&oCreatePixelShader));
    if (st == MH_OK || st == MH_ERROR_ALREADY_CREATED)
        st = enableHook(VTableEntry(device, kIDirect3DDevice9_CreatePixelShader));
    Log_Printf("HudShaders_Install: CreatePixelShader hook -> %d", static_cast<int>(st));

    MH_STATUS stVs = MH_CreateHook(VTableEntry(device, kIDirect3DDevice9_SetVertexShader),
        reinterpret_cast<void*>(&hkSetVertexShader), reinterpret_cast<void**>(&oSetVertexShader));
    if (stVs == MH_OK || stVs == MH_ERROR_ALREADY_CREATED)
        stVs = enableHook(VTableEntry(device, kIDirect3DDevice9_SetVertexShader));
    MH_STATUS stPs = MH_CreateHook(VTableEntry(device, kIDirect3DDevice9_SetPixelShader),
        reinterpret_cast<void*>(&hkSetPixelShader), reinterpret_cast<void**>(&oSetPixelShader));
    if (stPs == MH_OK || stPs == MH_ERROR_ALREADY_CREATED)
        stPs = enableHook(VTableEntry(device, kIDirect3DDevice9_SetPixelShader));
    g_setShaderHooksOk = (stVs == MH_OK && stPs == MH_OK);
    Log_Printf("HudShaders_Install: SetVertexShader/SetPixelShader cache hooks -> %d / %d",
        static_cast<int>(stVs), static_cast<int>(stPs));
}

bool HudShaders_IsHudDraw(IDirect3DDevice9* device)
{
    // Cheap exit before any COM calls or SRW locks.
    if (!g_anyHudShaders.load(std::memory_order_acquire))
        return false;
    if (g_setShaderHooksOk)
        return (g_boundVsIsPure2d && g_boundPsIsPure2d) || (g_boundVsIsLaserSprite && g_boundPsIsOrigHud);

    IDirect3DVertexShader9* vs = nullptr;
    IDirect3DPixelShader9* ps = nullptr;
    device->GetVertexShader(&vs);
    device->GetPixelShader(&ps);
    if (vs)
        vs->Release();
    if (ps)
        ps->Release();
    if (!vs || !ps)
        return false;

    AcquireSRWLockShared(&g_lock);
    const bool hud = (Contains(g_pure2dVs, vs) && Contains(g_pure2dPs, ps))
        || (Contains(g_laserSpriteVs, vs) && Contains(g_origHudPs, ps));
    ReleaseSRWLockShared(&g_lock);
    return hud;
}

bool HudShaders_IsLaserSpriteVs()
{
    return g_setShaderHooksOk && g_boundVsIsLaserSprite;
}

bool HudShaders_IsPure2dVs()
{
    return g_setShaderHooksOk && g_boundVsIsPure2d;
}

bool HudShaders_IsHazeRefractDraw(IDirect3DDevice9* device)
{
    if (!g_anyHazeRefractPs.load(std::memory_order_acquire))
        return false;
    if (g_setShaderHooksOk)
        return g_boundPsIsHazeRefract;

    IDirect3DPixelShader9* ps = nullptr;
    if (device)
        device->GetPixelShader(&ps);
    if (ps)
        ps->Release();
    if (!ps)
        return false;

    AcquireSRWLockShared(&g_lock);
    unsigned long hash = 0;
    const bool haze = FindHazeRefractHash(ps, &hash);
    if (haze)
        g_boundPsHazeHash = hash;
    ReleaseSRWLockShared(&g_lock);
    return haze;
}

unsigned long HudShaders_GetBoundPsHash()
{
    return g_boundPsHazeHash;
}

void HudShaders_GetCounts(int* hudVertexShaders, int* hudPixelShaders, unsigned* shadersSeen)
{
    AcquireSRWLockShared(&g_lock);
    *hudVertexShaders = static_cast<int>(g_pure2dVs.size() + g_laserSpriteVs.size());
    *hudPixelShaders = static_cast<int>(g_pure2dPs.size());
    *shadersSeen = g_vsSeen + g_psSeen;
    ReleaseSRWLockShared(&g_lock);
}
