#include "d3d9_hooks.h"
#include "constant_probe.h"
#include "pixel_constant_probe.h"
#include "head_hide_probe.h"
#include "camera_rig_hook.h"
#include "aim_finder.h"
#include "ammo.h"
#include "pose_guard.h"
#include "frame_times.h"
#include "boom_finder.h"
#include "fade_probe.h"
#include "fade_patch.h"
#include "culling_patch.h"
#include "partner_collision_patch.h"
#include "query_probe.h"
#include "skeleton_probe.h"
#include "state_probe.h"
#include "laser_patch.h"
#include "tremor_patch.h"
#include "filter_patch.h"
#include "hud_probe.h"
#include "../render/stereo_test.h"
#include "../render/bone_palette.h"
#include "../render/hud_shaders.h"
#include "../render/render_size.h"
#include "../vr/openxr_bridge.h"
#include "../vr/d3d12_addon_bridge.h"
#include "../ui/input_block.h"
#include "../ui/menu.h"
#include "../util/log.h"

#include <MinHook.h>
#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

// Developer diagnostics: the probes and captures used to find things in the
// game, plus the Phase 0 blinking quad. Off in released builds - players hit
// F-keys by accident, and some of these visibly break the camera or write
// large files into the game folder. Now shared, so the experiment hotkeys in
// the VR bridge and stereo path are gated by the same switch.
#include "../util/build_config.h"

namespace {

// Stable, widely-documented Direct3D9 COM vtable slot indices (unchanged
// since Windows XP/Vista; 0 = QueryInterface). Verified against the
// IDirect3D9 / IDirect3DDevice9 declaration order in d3d9.h.
constexpr size_t kIDirect3D9_CreateDevice = 16;
constexpr size_t kIDirect3DDevice9_EndScene = 42;

void* VTableEntry(void* pInterface, size_t index)
{
    void** vtable = *reinterpret_cast<void***>(pInterface);
    return vtable[index];
}

bool g_minHookInitialized = false;
bool g_deviceHooksInstalled = false;

void EnsureMinHookInitialized()
{
    if (g_minHookInitialized)
        return;
    MH_STATUS st = MH_Initialize();
    g_minHookInitialized = (st == MH_OK || st == MH_ERROR_ALREADY_INITIALIZED);
    Log_Printf("MH_Initialize -> %d", static_cast<int>(st));
}


// ---- Resolution ------------------------------------------------------------
// Each VR eye used to be half the backbuffer. Forcing a bigger backbuffer here
// (re5vr_res.txt, 2026-09-12 to 2026-09-14) turned out to be the wrong lever:
// RE5 sizes its scene targets from its own render size, not the backbuffer,
// and just copied the old-size image into the corner of the bigger frame. Full
// resolution per eye now asks RE5 itself for the size - render/render_size.cpp.

// Logs what the backbuffer ACTUALLY ended up as, which is the only proof that
// an override stuck: D3D9 is free to hand back something else, and dgVoodoo
// sits in the middle with opinions of its own.
void LogActualBackbuffer(IDirect3DDevice9* pDevice, const char* when)
{
    IDirect3DSurface9* bb = nullptr;
    if (FAILED(pDevice->GetBackBuffer(0, 0, D3DBACKBUFFER_TYPE_MONO, &bb)) || !bb) {
        Log_Printf("LogActualBackbuffer(%s): GetBackBuffer failed", when);
        return;
    }
    D3DSURFACE_DESC d = {};
    const HRESULT hr = bb->GetDesc(&d);
    bb->Release();
    if (FAILED(hr)) {
        Log_Printf("LogActualBackbuffer(%s): GetDesc failed (0x%08lX)", when, hr);
        return;
    }
    Log_Printf("LogActualBackbuffer(%s): backbuffer is %ux%u (format %d, multisample %d) - each VR eye gets %ux%u",
        when, d.Width, d.Height, static_cast<int>(d.Format), static_cast<int>(d.MultiSampleType),
        d.Width / 2, d.Height);
}

// ---- IDirect3D9::CreateDevice -------------------------------------------
//
// Phase 0 only needs to prove this proxy's hooks run inside the game's real
// D3D9 pipeline (log + on-screen debug quad) - it doesn't need an Ex
// device. Upgrading the game's own device to Ex (via CreateDeviceEx, for
// Phase 2's shared-surface textures) turned out to be fragile on this
// driver's windowed<->exclusive-fullscreen transition even after fixing
// every documented Ex restriction (SwapEffect, desktop BackBufferFormat,
// D3DCREATE_PUREDEVICE, pFullscreenDisplayMode) - PresentEx/ResetEx kept
// returning D3DERR_INVALIDCALL. Rather than keep fighting that, Phase 0
// leaves the game's device completely untouched (plain CreateDevice) and
// only hooks EndScene. Shared-surface textures for the VR bridge will come
// from a separate, dedicated hidden Ex device created later (Phase 2),
// decoupled from the game's own device/window lifecycle entirely.

typedef HRESULT(WINAPI* CreateDevice_t)(
    IDirect3D9* This,
    UINT Adapter,
    D3DDEVTYPE DeviceType,
    HWND hFocusWindow,
    DWORD BehaviorFlags,
    D3DPRESENT_PARAMETERS* pPresentationParameters,
    IDirect3DDevice9** ppReturnedDeviceInterface);

CreateDevice_t oCreateDevice = nullptr;

UINT SafeFullscreenRefreshHz(UINT requestedHz)
{
    if (requestedHz > 0 && requestedHz < 50) {
        DEVMODEA dm = {};
        dm.dmSize = sizeof(dm);
        if (EnumDisplaySettingsA(nullptr, ENUM_CURRENT_SETTINGS, &dm)
            && dm.dmDisplayFrequency >= 50 && dm.dmDisplayFrequency <= 500) {
            return static_cast<UINT>(dm.dmDisplayFrequency);
        }
        return 60u;
    }
    return requestedHz;
}

HRESULT WINAPI hkCreateDevice(
    IDirect3D9* This,
    UINT Adapter,
    D3DDEVTYPE DeviceType,
    HWND hFocusWindow,
    DWORD BehaviorFlags,
    D3DPRESENT_PARAMETERS* pPresentationParameters,
    IDirect3DDevice9** ppReturnedDeviceInterface)
{
    Log_Printf("hkCreateDevice: Adapter=%u DeviceType=%d BehaviorFlags=0x%08lX Windowed=%d %ux%u",
        Adapter, DeviceType, BehaviorFlags,
        pPresentationParameters ? pPresentationParameters->Windowed : -1,
        pPresentationParameters ? pPresentationParameters->BackBufferWidth : 0,
        pPresentationParameters ? pPresentationParameters->BackBufferHeight : 0);

    if (pPresentationParameters && !pPresentationParameters->Windowed
        && pPresentationParameters->FullScreen_RefreshRateInHz > 0
        && pPresentationParameters->FullScreen_RefreshRateInHz < 50) {
        const UINT safeHz = SafeFullscreenRefreshHz(pPresentationParameters->FullScreen_RefreshRateInHz);
        Log_Printf("hkCreateDevice: upgrading low fullscreen RefreshRate %uHz -> %uHz",
            pPresentationParameters->FullScreen_RefreshRateInHz, safeHz);
        pPresentationParameters->FullScreen_RefreshRateInHz = safeHz;
    }

    HRESULT hr = oCreateDevice(This, Adapter, DeviceType, hFocusWindow, BehaviorFlags,
        pPresentationParameters, ppReturnedDeviceInterface);

    if (SUCCEEDED(hr) && ppReturnedDeviceInterface && *ppReturnedDeviceInterface) {
        Log_Printf("hkCreateDevice: real CreateDevice succeeded");
        LogActualBackbuffer(*ppReturnedDeviceInterface, "after CreateDevice");
        Hooks_OnDeviceCreated(*ppReturnedDeviceInterface);
    } else {
        Log_Printf("hkCreateDevice: real CreateDevice failed (hr=0x%08lX)", hr);
    }

    return hr;
}

// ---- IDirect3DDevice9::EndScene: frame counter + Phase 0 debug quad ----

typedef HRESULT(WINAPI* EndScene_t)(IDirect3DDevice9* This);

EndScene_t oEndScene = nullptr;
UINT64 g_frameCounter = 0;

#if RE5VR_DIAGNOSTICS
struct DebugVertex {
    float x, y, z, rhw;
    DWORD color;
};

void DrawDebugQuad(IDirect3DDevice9* pDevice)
{
    const DWORD color = ((g_frameCounter / 30) % 2) ? 0xFFFF0000 : 0xFF00FF00;
    const float left = 10.0f, top = 10.0f, size = 40.0f;

    DebugVertex verts[4] = {
        { left,        top,        0.0f, 1.0f, color },
        { left + size, top,        0.0f, 1.0f, color },
        { left,        top + size, 0.0f, 1.0f, color },
        { left + size, top + size, 0.0f, 1.0f, color },
    };

    pDevice->SetTexture(0, nullptr);
    pDevice->SetTextureStageState(0, D3DTSS_COLOROP, D3DTOP_SELECTARG1);
    pDevice->SetTextureStageState(0, D3DTSS_COLORARG1, D3DTA_DIFFUSE);
    pDevice->SetTextureStageState(0, D3DTSS_ALPHAOP, D3DTOP_DISABLE);
    pDevice->SetRenderState(D3DRS_ZENABLE, FALSE);
    pDevice->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    pDevice->SetRenderState(D3DRS_LIGHTING, FALSE);
    pDevice->SetFVF(D3DFVF_XYZRHW | D3DFVF_DIFFUSE);

    // Never let this get caught up in stereo_test's draw duplication/
    // render-target redirection - it must always land on the real,
    // currently-visible backbuffer.
    StereoTest_SetSuppressed(true);
    pDevice->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, verts, sizeof(DebugVertex));
    StereoTest_SetSuppressed(false);
}
#endif


// ---- IDirect3DDevice9::Reset --------------------------------------------
// The game resets the device whenever display settings change, on some
// alt-tab paths, and when full resolution per eye switches its render size.
constexpr size_t kIDirect3DDevice9_Reset = 16;

typedef HRESULT(WINAPI* Reset_t)(IDirect3DDevice9* This, D3DPRESENT_PARAMETERS* pPresentationParameters);
Reset_t oReset = nullptr;

HRESULT WINAPI hkReset(IDirect3DDevice9* This, D3DPRESENT_PARAMETERS* pPresentationParameters)
{
    Log_Printf("hkReset: game asked for %ux%u (windowed=%d)",
        pPresentationParameters ? pPresentationParameters->BackBufferWidth : 0,
        pPresentationParameters ? pPresentationParameters->BackBufferHeight : 0,
        pPresentationParameters ? pPresentationParameters->Windowed : -1);
    RenderSize_OnBeforeReset(pPresentationParameters);
    if (pPresentationParameters && !pPresentationParameters->Windowed
        && pPresentationParameters->FullScreen_RefreshRateInHz > 0
        && pPresentationParameters->FullScreen_RefreshRateInHz < 50) {
        const UINT safeHz = SafeFullscreenRefreshHz(pPresentationParameters->FullScreen_RefreshRateInHz);
        Log_Printf("hkReset: upgrading low fullscreen RefreshRate %uHz -> %uHz",
            pPresentationParameters->FullScreen_RefreshRateInHz, safeHz);
        pPresentationParameters->FullScreen_RefreshRateInHz = safeHz;
    }
    Menu_OnBeforeReset(); // the menu's D3DPOOL_DEFAULT textures and buffers must go first
    StereoTest_OnBeforeDeviceReset(); // and so must the theatre's copy of the frame
    D3D12AddonBridge_NotifyReset(true);
    const HRESULT hr = oReset(This, pPresentationParameters);
    D3D12AddonBridge_NotifyReset(false);
    Menu_OnAfterReset();
    if (SUCCEEDED(hr)) {
        LogActualBackbuffer(This, "after Reset");
        StereoTest_OnDeviceReset();
    } else {
        Log_Printf("hkReset: Reset failed (hr=0x%08lX)", hr);
    }
    RenderSize_OnReset(hr);
    return hr;
}

constexpr size_t kIDirect3DDevice9_SetGammaRamp = 21;
constexpr DWORD kRvaSRenderPtr = 0xE345D4;
constexpr DWORD kOffSRenderGamma = 0x6C;

typedef void(WINAPI* SetGammaRamp_t)(IDirect3DDevice9* This, UINT iSwapChain, DWORD Flags, const D3DGAMMARAMP* pRamp);
SetGammaRamp_t oSetGammaRamp = nullptr;
D3DGAMMARAMP g_savedGameRamp = {};
bool g_haveSavedRamp = false;

void MakeIdentityGammaRamp(D3DGAMMARAMP& out)
{
    for (int i = 0; i < 256; ++i) {
        const WORD v = static_cast<WORD>(i * 257);
        out.red[i] = v;
        out.green[i] = v;
        out.blue[i] = v;
    }
}

void WINAPI hkSetGammaRamp(IDirect3DDevice9* This, UINT iSwapChain, DWORD Flags, const D3DGAMMARAMP* pRamp)
{
    if (pRamp) {
        g_savedGameRamp = *pRamp;
        g_haveSavedRamp = true;
        const double y = static_cast<double>(pRamp->red[128]) / 65535.0;
        constexpr double x = 128.0 / 255.0;
        if (y > 0.005 && y < 0.995) {
            float invGamma = static_cast<float>(std::log(y) / std::log(x));
            invGamma = (std::clamp)(invGamma, 0.25f, 4.0f);
            static float s_lastRampInvGamma = -1.0f;
            if (std::fabs(invGamma - s_lastRampInvGamma) > 0.01f) {
                s_lastRampInvGamma = invGamma;
                Log_Printf("hkSetGammaRamp: invGamma=%.3f (mid=%u)", invGamma,
                    static_cast<unsigned>(pRamp->red[128]));
            }
            D3D12AddonBridge_SetGammaExponent(invGamma);
        }
    }
    if (CameraRigHook_IsVrActive()) {
        D3DGAMMARAMP ident = {};
        MakeIdentityGammaRamp(ident);
        oSetGammaRamp(This, iSwapChain, Flags, &ident);
        return;
    }
    oSetGammaRamp(This, iSwapChain, Flags, pRamp);
}

bool ReadBytesSafe(const void* addr, void* out, size_t len)
{
    __try {
        std::memcpy(out, addr, len);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

void SyncVrBrightnessFromSRender(IDirect3DDevice9* pDevice)
{
    static float s_lastInvGamma = -1.0f;
    static int s_lastVrActive = -1;

    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    unsigned char* sRender = nullptr;
    float mGamma = 0.0f;
    if (base && ReadBytesSafe(reinterpret_cast<const void*>(base + kRvaSRenderPtr), &sRender, sizeof(sRender))
        && reinterpret_cast<uintptr_t>(sRender) >= 0x10000
        && ReadBytesSafe(sRender + kOffSRenderGamma, &mGamma, sizeof(mGamma))
        && std::isfinite(mGamma) && mGamma >= 0.35f && mGamma <= 3.0f) {
        const float invGamma = (std::clamp)(1.0f / mGamma, 0.25f, 4.0f);
        D3D12AddonBridge_SetGammaExponent(invGamma);
        if (std::fabs(invGamma - s_lastInvGamma) > 0.01f) {
            s_lastInvGamma = invGamma;
            Log_Printf("Brightness: sRender->mGamma=%.3f -> VR invGamma=%.3f", mGamma, invGamma);
        }
    }

    const int vrActive = CameraRigHook_IsVrActive() ? 1 : 0;
    if (vrActive != s_lastVrActive) {
        s_lastVrActive = vrActive;
        if (oSetGammaRamp && pDevice) {
            if (vrActive) {
                D3DGAMMARAMP ident = {};
                MakeIdentityGammaRamp(ident);
                oSetGammaRamp(pDevice, 0, 0, &ident);
                Log_Printf("Brightness: cleared windowed D3D9 gamma ramp for VR (single-pass VR blit)");
            } else if (g_haveSavedRamp) {
                oSetGammaRamp(pDevice, 0, 0, &g_savedGameRamp);
                Log_Printf("Brightness: restored native D3D9 gamma ramp for Flat Vanilla");
            }
        }
    }
}
// ---- IDirect3DDevice9::Present: the one true frame boundary ------------
// EndScene fires several times per rendered frame here (once per pass), so
// it can't mark "a new frame starts now". Present can: stereo_test latches
// the head pose there so every pass of the next frame uses the same one.
constexpr size_t kIDirect3DDevice9_Present = 17;

typedef HRESULT(WINAPI* Present_t)(IDirect3DDevice9* This, const RECT* pSourceRect, const RECT* pDestRect,
    HWND hDestWindowOverride, const RGNDATA* pDirtyRegion);
Present_t oPresent = nullptr;

// ---- Dynamic headset refresh-rate pacing & RE5 sMain delta-time lock ----
typedef void(__fastcall* SMainUpdateTimer_t)(void* sMain, void* edx);
SMainUpdateTimer_t oSMainUpdateTimer = nullptr;
bool g_smainTimerHooked = false;
int g_smainTimerAttempts = 0;

void __fastcall hkSMainUpdateTimer(void* sMain, void* edx)
{
    static bool s_savedOrig = false;
    static float s_origMaxFps = 120.0f;
    static uint8_t s_origFixedTime = 0;
    static float s_loggedPeriodMs = 0.0f;

    unsigned char* base = static_cast<unsigned char*>(sMain);
    const bool vrActive = VRBridge_IsSessionRunning();
    const float periodMs = vrActive ? VRBridge_GetNominalDisplayPeriodMs() : 0.0f;
    const bool lockActive = vrActive && base && periodMs >= 5.0f && periodMs <= 25.0f;

    if (lockActive) {
        if (!s_savedOrig) {
            s_origMaxFps = *reinterpret_cast<const float*>(base + 0x3C);
            s_origFixedTime = *reinterpret_cast<const uint8_t*>(base + 0x40);
            s_savedOrig = true;
        }
        // Unlock above 120 Hz and enforce variable timestep so RE5's internal
        // sleep loop never fights our phase-locked OpenXR xrWaitFrame cadence.
        *reinterpret_cast<float*>(base + 0x3C) = 240.0f;
        *reinterpret_cast<uint8_t*>(base + 0x40) = 0;
    } else if (base && s_savedOrig) {
        *reinterpret_cast<float*>(base + 0x3C) = s_origMaxFps;
        *reinterpret_cast<uint8_t*>(base + 0x40) = s_origFixedTime;
        s_savedOrig = false;
    }

    oSMainUpdateTimer(sMain, edx);

    if (lockActive) {
        const float nomFps = *reinterpret_cast<const float*>(base + 0x38);
        const float timeScale = *reinterpret_cast<const float*>(base + 0x74);
        float* pDt = reinterpret_cast<float*>(base + 0x68);
        const float rawDt = *pDt;
        const float idealDt = (nomFps > 1.0f ? nomFps : 60.0f) * (periodMs / 1000.0f) * timeScale;

        if (timeScale > 0.01f && rawDt > 0.0f && idealDt > 0.0f) {
            float snappedDt = rawDt;
            bool snapped = false;
            if (rawDt >= idealDt * 0.80f && rawDt <= idealDt * 1.25f) {
                snappedDt = idealDt;
                snapped = true;
            } else if (rawDt >= idealDt * 1.80f && rawDt <= idealDt * 2.25f) {
                snappedDt = idealDt * 2.0f;
                snapped = true;
            }
            if (snapped) {
                *pDt = snappedDt;
                // Keep sMain's QPC accumulator phase-aligned so sub-ms scheduling
                // jitter does not accumulate into periodic double/half steps.
                *reinterpret_cast<int64_t*>(base + 0x50) = *reinterpret_cast<const int64_t*>(base + 0x48);
            }
        }
        if (std::fabs(periodMs - s_loggedPeriodMs) > 0.25f) {
            s_loggedPeriodMs = periodMs;
            Log_Printf("FramePacer: synced to %.1f Hz (period %.2f ms, base step %.4f)",
                1000.0f / periodMs, periodMs, (nomFps > 1.0f ? nomFps : 60.0f) * (periodMs / 1000.0f));
        }
    }
}

void EnsureTimingHookInstalled()
{
    if (g_smainTimerHooked || g_smainTimerAttempts >= 60)
        return;
    static ULONGLONG s_lastTryMs = 0;
    const ULONGLONG now = GetTickCount64();
    if (s_lastTryMs && now - s_lastTryMs < 500)
        return;
    s_lastTryMs = now;
    ++g_smainTimerAttempts;

    const uintptr_t exeBase = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    if (!exeBase)
        return;
    void* target = reinterpret_cast<void*>(exeBase + 0x26E60);
    static const unsigned char kExpected[10] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF8, 0x83, 0xEC, 0x30, 0x53 };
    unsigned char seen[sizeof(kExpected)] = {};
    if (!ReadBytesSafe(target, seen, sizeof(seen)))
        return;
    if (std::memcmp(seen, kExpected, sizeof(kExpected)) != 0) {
        if (g_smainTimerAttempts == 1 || g_smainTimerAttempts == 60) {
            Log_Printf("FramePacer: exe+26E60 bytes %02X %02X %02X %02X - waiting for unpacker (attempt %d)",
                seen[0], seen[1], seen[2], seen[3], g_smainTimerAttempts);
        }
        return;
    }

    MH_STATUS st = MH_CreateHook(target, reinterpret_cast<void*>(&hkSMainUpdateTimer),
        reinterpret_cast<void**>(&oSMainUpdateTimer));
    if (st == MH_OK || st == MH_ERROR_ALREADY_CREATED)
        st = Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(target) : MH_EnableHook(target);
    if (st == MH_OK) {
        g_smainTimerHooked = true;
        Log_Printf("FramePacer: sMain::updateTimer hook at exe+26E60 enabled (attempt %d)", g_smainTimerAttempts);
    }
}

HRESULT WINAPI hkPresent(IDirect3DDevice9* This, const RECT* pSourceRect, const RECT* pDestRect,
    HWND hDestWindowOverride, const RGNDATA* pDirtyRegion)
{
    EnsureTimingHookInstalled();
    SyncVrBrightnessFromSRender(This);

    // How many frames a second this machine is actually drawing (2026-09-24,
    // user: "I bet my game is getting 62fps vs his 120"). Worth settling with a
    // number rather than an inference: two machines sharing arms run the same
    // solve at whatever rate each of them draws, and every per-frame constant
    // in it means something different at 40 than at 120. Present is one real
    // frame, which EndScene is not - the game calls that dozens of times a
    // frame - so this is the only honest count, and it costs one integer.
    {
        static unsigned s_frames = 0;
        static unsigned long long s_sinceMs = 0;
        const unsigned long long nowFps = GetTickCount64();
        ++s_frames;
        if (!s_sinceMs)
            s_sinceMs = nowFps;
        else if (nowFps - s_sinceMs >= 5000) {
            Log_Printf("Frames: %.1f a second over the last %.1f s", s_frames * 1000.0 / (nowFps - s_sinceMs),
                (nowFps - s_sinceMs) / 1000.0);
            s_frames = 0;
            s_sinceMs = nowFps;
        }
    }

    // Render VR-only 3D overlays (e.g. held shotgun shell) before flatscreen theatre capture.
    StereoTest_DrawOverlays(This);

    // The theatre first, then the menu on top of it. A menu or a cutscene has
    // been drawn flat across the whole back buffer; this copies it onto a
    // screen in each eye. The mod's own menu is drawn afterwards so that it
    // stays where it always is rather than being pasted onto the film.
    StereoTest_ComposeTheatre(This);

    // Before the real Present, so the menu is in the frame that reaches the
    // monitor and the headset.
    LARGE_INTEGER pStart;
    QueryPerformanceCounter(&pStart);
    Menu_OnPresent(This);
    {
        LARGE_INTEGER now;
        QueryPerformanceCounter(&now);
        FrameTimes_Note(kPhaseMenu, now.QuadPart - pStart.QuadPart);
    }
    StereoTest_PrePresent();
    const HRESULT hr = oPresent(This, pSourceRect, pDestRect, hDestWindowOverride, pDirtyRegion);
    StereoTest_NotePresented();
    VRBridge_WaitForNextFrameTick();
    LARGE_INTEGER afterPresent;
    QueryPerformanceCounter(&afterPresent);
    StereoTest_OnPresent();
    CameraRigHook_OnPresent();
    RenderSize_OnPresent(This);
    {
        LARGE_INTEGER now;
        QueryPerformanceCounter(&now);
        FrameTimes_Note(kPhasePresent, now.QuadPart - afterPresent.QuadPart);
    }
    FrameTimes_NotePresent();
#if RE5VR_DIAGNOSTICS
    HudProbe_OnPresent(); // K: record the HUD's draw calls
#endif
    return hr;
}

HRESULT WINAPI hkEndScene(IDirect3DDevice9* This)
{
    // The menu's / overlay's own scene: none of the per-frame work below belongs to it.
    if (Menu_IsDrawing() || StereoTest_IsOverlayDrawing())
        return oEndScene(This);
    ++g_frameCounter;

    // Where the time goes (2026-09-18). Three likely causes were picked off
    // the source and removed, and none of them was the tester's rhythmic drop
    // from 120 to 96. Running dgVoodoo without this DLL is rock solid, so the
    // cost is here somewhere; this measures each phase instead of guessing at
    // it again. Two QPC reads per phase, no allocation, no I/O, and the numbers
    // are read out in the menu's Status tab.
    LARGE_INTEGER phaseStart;
    QueryPerformanceCounter(&phaseStart);
    const LARGE_INTEGER frameStart = phaseStart;
    const auto phase = [&phaseStart](int which) {
        LARGE_INTEGER now;
        QueryPerformanceCounter(&now);
        FrameTimes_Note(which, now.QuadPart - phaseStart.QuadPart);
        phaseStart = now;
    };

    // Poll the F8 stereo-test toggle first.
    StereoTest_OnEndScene(This);
    phase(kPhaseStereo);
    CameraRigHook_OnEndScene();
    phase(kPhaseCamera);
    AimFinder_OnEndScene(); // reports if a watch window has finished
    Ammo_OnEndScene();      // reads back what the magazine hook has found
    BonePalette_OnEndScene(); // ties the shader's bone table to the skeleton
    PoseGuard_Tick();       // re-arms the arm-pose watch on any new threads
    phase(kPhaseGuard);
#if RE5VR_DIAGNOSTICS
    BoomFinder_OnEndScene();   // F5: hardware-watchpoint finder
    StateProbe_OnEndScene();   // "=": game-state capture
    SkeletonProbe_OnEndScene();
#endif
#if RE5VR_DIAGNOSTICS
    // All three only REPORT - they do no work the game depends on - and each
    // ends in a rate-limited Log_Printf, which is a mutex and an fflush on the
    // render thread. At three, five and ten seconds their cadences overlap into
    // something close to once a second, and the frame timer caught them: every
    // other phase stayed under 0.3 ms while this one reached 2 ms, which is
    // precisely the 120 to 96 a tester measured (2026-09-18). Found by measuring
    // after three wrong guesses at it.
    FadePatch_OnEndScene();
    CullingPatch_OnEndScene();
    QueryProbe_OnEndScene();
#endif
    phase(kPhasePatches);

    // At this point the game's own rendering for this frame is completely
    // finished (backbuffer holds the final, fully composited/tonemapped
    // image - side-by-side if stereo_test is on) - the right moment to
    // grab it and submit to the headset, before anything else (like the
    // debug quad below) draws on top of it.
    VRBridge_OnEndScene(This);
    phase(kPhaseSubmit);

#if RE5VR_DIAGNOSTICS
    DrawDebugQuad(This);
    ConstantProbe_OnEndScene();      // F6/F9/F10 (F10 visibly shears the camera)
    PixelConstantProbe_OnEndScene(); // Page Up/Down, Delete
    HeadHideProbe_OnEndScene();      // F1-F3, F11, F12 (F12 is Steam's screenshot key)
#endif

#if RE5VR_DIAGNOSTICS
    // Also a disk write on a render thread, for the same reason as the pacing
    // line above: a heartbeat is worth having while debugging and worth nothing
    // to a player.
    if (g_frameCounter % 300 == 0)
        Log_Printf("hkEndScene: frame %llu", g_frameCounter);
#endif

    FrameTimes_EndFrame(frameStart.QuadPart);
    return oEndScene(This);
}

} // namespace

static bool g_batchHookInstall = false;

bool Hooks_IsBatchHookInstall()
{
    return g_batchHookInstall;
}

void Hooks_OnD3D9ExCreated(IDirect3D9Ex* pD3D9Ex)
{
    EnsureMinHookInitialized();
    if (!g_minHookInitialized)
        return;

    void* pTarget = VTableEntry(pD3D9Ex, kIDirect3D9_CreateDevice);

    MH_STATUS st = MH_CreateHook(pTarget, reinterpret_cast<void*>(&hkCreateDevice),
        reinterpret_cast<void**>(&oCreateDevice));
    if (st != MH_OK && st != MH_ERROR_ALREADY_CREATED) {
        Log_Printf("Hooks_OnD3D9ExCreated: MH_CreateHook(CreateDevice) failed -> %d", static_cast<int>(st));
        return;
    }

    st = MH_EnableHook(pTarget);
    Log_Printf("Hooks_OnD3D9ExCreated: CreateDevice hook enabled -> %d", static_cast<int>(st));
}

void Hooks_OnDeviceCreated(IDirect3DDevice9* pDevice)
{
    if (g_deviceHooksInstalled)
        return;
    g_deviceHooksInstalled = true;

    EnsureMinHookInitialized();
    if (!g_minHookInitialized)
        return;

    const unsigned long long t0 = GetTickCount64();
    g_batchHookInstall = true;

    void* pTarget = VTableEntry(pDevice, kIDirect3DDevice9_EndScene);
    MH_STATUS st = MH_CreateHook(pTarget, reinterpret_cast<void*>(&hkEndScene),
        reinterpret_cast<void**>(&oEndScene));
    if (st != MH_OK && st != MH_ERROR_ALREADY_CREATED) {
        g_batchHookInstall = false;
        Log_Printf("Hooks_OnDeviceCreated: MH_CreateHook(EndScene) failed -> %d", static_cast<int>(st));
        return;
    }

    st = MH_QueueEnableHook(pTarget);
    Log_Printf("Hooks_OnDeviceCreated: EndScene hook queued -> %d", static_cast<int>(st));

    void* pPresent = VTableEntry(pDevice, kIDirect3DDevice9_Present);
    st = MH_CreateHook(pPresent, reinterpret_cast<void*>(&hkPresent), reinterpret_cast<void**>(&oPresent));
    if (st == MH_OK || st == MH_ERROR_ALREADY_CREATED)
        st = MH_QueueEnableHook(pPresent);
    Log_Printf("Hooks_OnDeviceCreated: Present hook queued -> %d", static_cast<int>(st));

    // Reset: the menu has to release its D3DPOOL_DEFAULT resources around it.
    void* pReset = VTableEntry(pDevice, kIDirect3DDevice9_Reset);
    st = MH_CreateHook(pReset, reinterpret_cast<void*>(&hkReset), reinterpret_cast<void**>(&oReset));
    if (st == MH_OK || st == MH_ERROR_ALREADY_CREATED)
        st = MH_QueueEnableHook(pReset);
    Log_Printf("Hooks_OnDeviceCreated: Reset hook queued -> %d", static_cast<int>(st));

    void* pSetGammaRamp = VTableEntry(pDevice, kIDirect3DDevice9_SetGammaRamp);
    st = MH_CreateHook(pSetGammaRamp, reinterpret_cast<void*>(&hkSetGammaRamp), reinterpret_cast<void**>(&oSetGammaRamp));
    if (st == MH_OK || st == MH_ERROR_ALREADY_CREATED)
        st = MH_QueueEnableHook(pSetGammaRamp);
    Log_Printf("Hooks_OnDeviceCreated: SetGammaRamp hook queued -> %d", static_cast<int>(st));

    ConstantProbe_Install(pDevice);
#if RE5VR_DIAGNOSTICS
    PixelConstantProbe_Install(pDevice);
#endif
    QueryProbe_Install(pDevice);
    // Before the game loads its shaders, so every one of them is hashed at creation.
    HudShaders_Install(pDevice);
    StereoTest_Install(pDevice);
    RenderSize_Install();
    VRBridge_Install();
    CameraRigHook_Install();
    EnsureTimingHookInstalled();
    FadePatch_Install();
    CullingPatch_Install();
    PartnerCollisionPatch_Install();
    LaserPatch_Install();
    TremorPatch_Install();
    Ammo_Install();
    FilterPatch_Install();
#if RE5VR_DIAGNOSTICS
    HudProbe_Install();
#endif
    // Last: loading re5vr.ini applies settings through everything above.
    InputBlock_Install();

    g_batchHookInstall = false;
    const MH_STATUS applySt = MH_ApplyQueued();
    Log_Printf("Hooks_OnDeviceCreated: MH_ApplyQueued -> %d in %llu ms",
        static_cast<int>(applySt), GetTickCount64() - t0);

    Menu_Install(pDevice);
}
