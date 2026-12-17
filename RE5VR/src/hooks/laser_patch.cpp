#include "laser_patch.h"
#include "d3d9_hooks.h"
#include "arm_ik.h"
#include "camera_rig_hook.h"
#include "../util/log.h"

#include <windows.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include <MinHook.h>

// ---- Why (2026-09-11) --------------------------------------------------
// RE5 draws a laser sight when you aim with a gamepad and a crosshair when you
// aim with the mouse. In VR there is no HUD, so the laser is the only aiming
// aid - and the user wants it with the mouse on a monitor too.
//
// Found by diffing the game's code with the community trainer's laser-sight
// toggle off and on (state_probe.cpp captures): it changes exactly three
// conditional jumps (je, 74) into unconditional ones (jmp, EB). Two of them
// follow a call to re5dx9.exe+75C4F0, which the laser code asks before
// drawing and which answers "yes" in mouse mode; the third skips a call that
// sets [obj+0x2918] - by the look of it, the crosshair. This applies the same
// three bytes, after checking the original instructions are all there.
//
// (The first attempt looked for a data flag instead, and forcing candidate
// bytes from an outside process blue-screened the PC - see project memory.)

namespace {

constexpr DWORD kLaserTraceRva = 0x768E10;
typedef int (__thiscall *LaserTraceFn)(void* thisPtr);
LaserTraceFn g_origLaserTrace = nullptr;
std::atomic<bool> g_userLaserOn { true };
std::atomic<float> g_tpAimX { 0.0f };
std::atomic<float> g_tpAimY { 0.0f };
std::atomic<float> g_tpAimZ { 0.0f };
std::atomic<ULONGLONG> g_tpAimMs { 0 };

void ClearLaserSightVisible(unsigned char* character)
{
    __try {
        unsigned char* laserObj = *reinterpret_cast<unsigned char* const*>(character + 0x26DC);
        if (reinterpret_cast<uintptr_t>(laserObj) >= 0x10000) {
            *reinterpret_cast<unsigned char*>(laserObj + 0x204) = 0;
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
}

int __fastcall LaserTrace_Hook(void* thisPtr, void* dummyEdx)
{
    unsigned char* c = static_cast<unsigned char*>(thisPtr);
    bool overridden = false;
    if (c) {
        float capcomOrig[3] = {};
        float dummyDir[3] = {};

        std::memcpy(capcomOrig, c + 0x2710, sizeof(capcomOrig));
        if (capcomOrig[0] == 0.0f && capcomOrig[1] == 0.0f && capcomOrig[2] == 0.0f)
            std::memcpy(capcomOrig, c + 0x26f0, sizeof(capcomOrig));

        float finalOrig[3], finalDir[3], finalBack[3];
        if (ArmIk_TransformLaserRayEx(thisPtr, capcomOrig, dummyDir, finalOrig, finalDir, finalBack)) {
            float targ[3] = {
                finalOrig[0] + finalDir[0] * 10000.0f,
                finalOrig[1] + finalDir[1] * 10000.0f,
                finalOrig[2] + finalDir[2] * 10000.0f
            };

            // Raycast back-start (rear of weapon along bore line) AND visual laser emitter origin:
            std::memcpy(c + 0x26f0, finalBack, sizeof(finalBack));
            std::memcpy(c + 0x2710, finalOrig, sizeof(finalOrig));

            // Raycast target AND previous/interpolated target coordinates:
            std::memcpy(c + 0x2720, targ, sizeof(targ));
            std::memcpy(c + 0x2730, targ, sizeof(targ));
            std::memcpy(c + 0x2740, targ, sizeof(targ));

            // Normalized direction:
            std::memcpy(c + 0x2750, finalDir, sizeof(finalDir));

            // Clear Capcom's lerp and aim transition flags so the beam stays 100% rigid with the weapon:
            c[0x2764] = 0;
            *reinterpret_cast<float*>(c + 0x276c) = 0.0f;
            overridden = true;
        }
    }
    int res = g_origLaserTrace ? g_origLaserTrace(thisPtr) : 0;
    if (thisPtr && !overridden && !CameraRigHook_IsEnabled() && CameraRigHook_IsThirdPersonHeadAiming()) {
        unsigned char* c = static_cast<unsigned char*>(thisPtr);
        float hit[3] = {};
        std::memcpy(hit, c + 0x2720, sizeof(hit));
        if (std::isfinite(hit[0]) && std::isfinite(hit[1]) && std::isfinite(hit[2])
            && (hit[0] != 0.0f || hit[1] != 0.0f || hit[2] != 0.0f)) {
            g_tpAimX.store(hit[0], std::memory_order_relaxed);
            g_tpAimY.store(hit[1], std::memory_order_relaxed);
            g_tpAimZ.store(hit[2], std::memory_order_relaxed);
            g_tpAimMs.store(GetTickCount64(), std::memory_order_release);
        }
    }
    if (overridden && thisPtr) {
        unsigned char* c = static_cast<unsigned char*>(thisPtr);
        // Ensure visual hit point reflects the collision trace result without lag:
        std::memcpy(c + 0x2740, c + 0x2720, 12);
        if (!g_userLaserOn.load(std::memory_order_relaxed)) {
            ClearLaserSightVisible(c);
        }
    }
    return res;
}

constexpr DWORD kCreateEffectRva = 0x7570E0;
typedef void(__thiscall* CreateEffectFn)(void* thisPtr, int effectId, void* transform);
CreateEffectFn g_origCreateEffect = nullptr;

void __fastcall CreateEffect_Hook(void* thisPtr, void* dummyEdx, int effectId, void* transform)
{
    (void)dummyEdx;
    alignas(16) float vrBuf[16] = {};
    void* actualTransform = transform;
    if (CameraRigHook_IsVrActive() && thisPtr && transform && ArmIk_IsActiveWeapon(thisPtr)) {
        bool isMat4x4 = false;
        float deltaCm = 0.0f;
        if (ArmIk_TransformWeaponEffectArg(thisPtr, transform, vrBuf, &isMat4x4, &deltaCm)) {
            actualTransform = vrBuf;
            static int s_efxLog1 = 0;
            if (s_efxLog1 < 16) {
                ++s_efxLog1;
                Log_Printf("CreateEffectHook: fn=1 wep=%p efx=%d mat=%d delta=%.1f cm",
                    thisPtr, effectId, isMat4x4 ? 1 : 0, deltaCm);
            }
        }
    }
    if (g_origCreateEffect) {
        g_origCreateEffect(thisPtr, effectId, actualTransform);
    }
}

constexpr DWORD kCreateEffect2Rva = 0x757110;
typedef void(__thiscall* CreateEffect2Fn)(void* thisPtr, int effectId, void* transform, int parent);
CreateEffect2Fn g_origCreateEffect2 = nullptr;

void __fastcall CreateEffect2_Hook(void* thisPtr, void* dummyEdx, int effectId, void* transform, int parent)
{
    (void)dummyEdx;
    alignas(16) float vrBuf[16] = {};
    void* actualTransform = transform;
    if (CameraRigHook_IsVrActive() && thisPtr && transform && ArmIk_IsActiveWeapon(thisPtr)) {
        bool isMat4x4 = false;
        float deltaCm = 0.0f;
        if (ArmIk_TransformWeaponEffectArg(thisPtr, transform, vrBuf, &isMat4x4, &deltaCm)) {
            actualTransform = vrBuf;
            static int s_efxLog2 = 0;
            if (s_efxLog2 < 16) {
                ++s_efxLog2;
                Log_Printf("CreateEffectHook: fn=2 wep=%p efx=%d mat=%d delta=%.1f cm",
                    thisPtr, effectId, isMat4x4 ? 1 : 0, deltaCm);
            }
        }
    }
    if (g_origCreateEffect2) {
        g_origCreateEffect2(thisPtr, effectId, actualTransform, parent);
    }
}

struct Patch {
    DWORD rva;          // "test r8,r8 / je rel8"; the je opcode is at +2
    BYTE original[4];
};

constexpr Patch kPatches[] = {
    { 0x769A8F, { 0x84, 0xDB, 0x74, 0x17 } },
    { 0x776DBF, { 0x84, 0xC0, 0x74, 0x23 } },
    { 0x77714F, { 0x84, 0xC0, 0x74, 0x0B } },
};
constexpr int kJumpOpcode = 2;
constexpr BYTE kJmpShort = 0xEB;

bool g_applied = false;  // the three jumps are currently ours
bool g_available = false; // and the site matched, so they can be
bool g_wanted = true;

// Writes the jump opcode, or puts the original one back. One byte each, three
// places, and the bytes were checked before any of this ran.
void SetJumps(bool on)
{
    BYTE* exe = reinterpret_cast<BYTE*>(GetModuleHandleA(nullptr));
    for (const Patch& p : kPatches) {
        BYTE* jump = exe + p.rva + kJumpOpcode;
        const BYTE want = on ? kJmpShort : p.original[kJumpOpcode];
        if (*jump == want)
            continue;
        DWORD oldProtect = 0;
        VirtualProtect(jump, 1, PAGE_EXECUTE_READWRITE, &oldProtect);
        *jump = want;
        VirtualProtect(jump, 1, oldProtect, &oldProtect);
        FlushInstructionCache(GetCurrentProcess(), jump, 1);
    }
    g_applied = on;
}

// Original bytes, or already patched (the trainer's toggle is on).
bool LooksRight(const BYTE* at, const Patch& p)
{
    if (std::memcmp(at, p.original, sizeof(p.original)) == 0)
        return true;
    BYTE patched[4];
    std::memcpy(patched, p.original, sizeof(patched));
    patched[kJumpOpcode] = kJmpShort;
    return std::memcmp(at, patched, sizeof(patched)) == 0;
}

} // namespace

void LaserPatch_Install()
{
    if (g_available)
        return;
    BYTE* exe = reinterpret_cast<BYTE*>(GetModuleHandleA(nullptr));

    // All or nothing: one unexpected site means a different game build.
    for (const Patch& p : kPatches) {
        const BYTE* at = exe + p.rva;
        if (!LooksRight(at, p)) {
            Log_Printf("LaserPatch: exe+%lX holds %02X %02X %02X %02X, not the expected instructions - laser left as the game has it",
                p.rva, at[0], at[1], at[2], at[3]);
            return;
        }
    }
    g_available = true;
    SetJumps(g_wanted);
    Log_Printf("LaserPatch: laser sight %s (exe+769A91, +776DC1, +777151: je -> jmp, same as the trainer's toggle)",
        g_wanted ? "forced on" : "left to the game and to any other mod");

    // Hook mouse laser collision raycast to lock laser to the VR weapon muzzle:
    void* traceTarget = exe + kLaserTraceRva;
    MH_STATUS st = MH_CreateHook(traceTarget, reinterpret_cast<void*>(&LaserTrace_Hook), reinterpret_cast<void**>(&g_origLaserTrace));
    if (st == MH_OK) {
        if (Hooks_IsBatchHookInstall())
            MH_QueueEnableHook(traceTarget);
        else
            MH_EnableHook(traceTarget);
        Log_Printf("LaserPatch: hooked mouse laser collision trace at re5dx9.exe+%lX", kLaserTraceRva);
    } else {
        Log_Printf("LaserPatch: failed to hook mouse laser trace (%d)", static_cast<int>(st));
    }

    auto installHook = [&](DWORD rva, void* detour, void** orig, const char* name) {
        void* target = exe + rva;
        MH_STATUS hookSt = MH_CreateHook(target, detour, orig);
        if (hookSt == MH_OK) {
            if (Hooks_IsBatchHookInstall())
                MH_QueueEnableHook(target);
            else
                MH_EnableHook(target);
            Log_Printf("LaserPatch: hooked %s at re5dx9.exe+%lX", name, rva);
        } else {
            Log_Printf("LaserPatch: failed to hook %s (%d)", name, static_cast<int>(hookSt));
        }
    };
    installHook(kCreateEffectRva, reinterpret_cast<void*>(&CreateEffect_Hook),
        reinterpret_cast<void**>(&g_origCreateEffect), "cWp::createEffect");
    installHook(kCreateEffect2Rva, reinterpret_cast<void*>(&CreateEffect2_Hook),
        reinterpret_cast<void**>(&g_origCreateEffect2), "cWp::createEffect2");
}

bool LaserPatch_IsAvailable()
{
    return g_available;
}

bool LaserPatch_IsForcedOn()
{
    return g_wanted;
}

void LaserPatch_SetForcedOn(bool on)
{
    if (g_wanted == on && g_applied == (on && g_available))
        return;
    g_wanted = on;
    if (!g_available)
        return;
    SetJumps(on);
    Log_Printf("LaserPatch: laser sight %s", on ? "forced on" : "left to the game and to any other mod");
}

bool LaserPatch_IsUserLaserOn()
{
    return g_userLaserOn.load(std::memory_order_relaxed);
}

void LaserPatch_SetUserLaserOn(bool on)
{
    g_userLaserOn.store(on, std::memory_order_relaxed);
    Log_Printf("LaserPatch: tactical laser switch -> %s", on ? "ON" : "OFF");
}

bool LaserPatch_ToggleUserLaser()
{
    const bool next = !g_userLaserOn.load(std::memory_order_relaxed);
    g_userLaserOn.store(next, std::memory_order_relaxed);
    Log_Printf("LaserPatch: tactical laser switch toggled -> %s", next ? "ON" : "OFF");
    return next;
}

bool LaserPatch_GetThirdPersonAimPoint(float outWorld[3])
{
    if (!outWorld)
        return false;
    const ULONGLONG ms = g_tpAimMs.load(std::memory_order_acquire);
    if (!ms || GetTickCount64() - ms > 150ull)
        return false;
    outWorld[0] = g_tpAimX.load(std::memory_order_relaxed);
    outWorld[1] = g_tpAimY.load(std::memory_order_relaxed);
    outWorld[2] = g_tpAimZ.load(std::memory_order_relaxed);
    return true;
}
