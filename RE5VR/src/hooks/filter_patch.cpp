#include "filter_patch.h"
#include "d3d9_hooks.h"
#include "camera_rig_hook.h"
#include "../util/log.h"

#include <MinHook.h>
#include <windows.h>

#include <atomic>
#include <cstring>

// ---- Why (2026-09-12) --------------------------------------------------
// A tester asked for RE5's colour filter - the heavy yellow grade - to be
// removable. The community trainer has that option, so the same trick as the
// laser sight found it: capture the game's code with the option off and on
// (state_probe.cpp) and diff. It changes exactly one byte.
//
// The site copies a block of effect settings and decides the effect's own
// "enabled" flag:
//     cmp  byte ptr [edx+44h], 0
//     je   skip                     <- exe+3C2FF7, this jump
//     cmp  dword ptr [edx+48h], 0
//     je   skip
//     mov  ecx, 1
//     jmp  store
//   skip:
//     xor  ecx, ecx
//   store:
//     mov  byte ptr [eax+64h], cl
// Forcing the jump makes that flag always 0, so the filter never turns on.
// Unlike the laser patch this one is reversible at runtime: the game re-runs
// this copy as settings change, so the picture follows the toggle. Applied at
// startup - the tester who asked for it wanted the grade gone - and the menu
// puts the original look back for anyone who prefers it.

namespace {

constexpr DWORD kRva = 0x3C2FF3;                              // "cmp byte ptr [edx+44h],0 / je"
constexpr BYTE kOriginal[6] = { 0x80, 0x7A, 0x44, 0x00, 0x74, 0x0D };

constexpr DWORD kRvaBioHazeDraw = 0x42C4C0;                   // uBioHazeFilter::draw (ret 4)
constexpr BYTE kBioHazePrologue[11] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x54, 0x53, 0x56 };
constexpr DWORD kRvaHazeDraw = 0x078010;                      // uHazeFilter::draw (ret 4)
constexpr BYTE kHazePrologue[11] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x64, 0x53, 0x56 };
constexpr DWORD kRvaVolumeNoiseDraw = 0x06B230;               // uVolumeNoiseFilter::draw (ret 4)
constexpr BYTE kVolumeNoisePrologue[14] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x64, 0x53, 0x56, 0x8B, 0x75, 0x08 };
constexpr DWORD kRvaNoiseFogDraw = 0x06C180;                  // uNoiseFogFilter::draw (ret 4)
constexpr BYTE kNoiseFogPrologue[14] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x83, 0xEC, 0x64, 0x53, 0x56, 0x8B, 0x75, 0x08 };
constexpr DWORD kRvaDofDraw = 0x063DC0;                       // uDOFFilter::draw
constexpr BYTE kDofPrologue[11] = { 0xA1, 0x2C, 0x45, 0x23, 0x01, 0x83, 0xB8, 0xD4, 0x68, 0x00, 0x00 };
constexpr DWORD kRvaMotionBlurDraw = 0x070990;                // uMotionBlurFilter::draw
constexpr BYTE kMotionBlurPrologue[11] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF0, 0x8B, 0x15, 0x2C, 0x45, 0x23 };
constexpr DWORD kRvaFishEyeDraw = 0x0799B0;                   // uFishEyeFilter::draw
constexpr BYTE kFishEyePrologue[11] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF8, 0x83, 0xEC, 0x0C, 0x53, 0x56 };
constexpr DWORD kRvaMovieDraw = 0x23F4D0;                     // uMovie::draw (ret 4)
constexpr BYTE kMoviePrologue[12] = { 0x55, 0x8B, 0xEC, 0x83, 0xE4, 0xF8, 0x83, 0xEC, 0x74, 0x53, 0x56, 0x57 };
constexpr DWORD kRvaCinemaScopeDraw = 0x44F9F0;               // uCinemaScope::draw (ret 4)
constexpr BYTE kCinemaScopePrologue[16] = { 0x83, 0xEC, 0x18, 0x53, 0x55, 0x8B, 0x6C, 0x24, 0x24, 0x8B, 0x45, 0x08, 0x56, 0x57, 0x8B, 0xF9 };

using HazeDrawFn = void(__fastcall*)(void* self, void* edxUnused, void* arg);
HazeDrawFn g_origBioHazeDraw = nullptr;
HazeDrawFn g_origHazeDraw = nullptr;
HazeDrawFn g_origVolumeNoiseDraw = nullptr;
HazeDrawFn g_origNoiseFogDraw = nullptr;
HazeDrawFn g_origDofDraw = nullptr;
HazeDrawFn g_origMotionBlurDraw = nullptr;
HazeDrawFn g_origFishEyeDraw = nullptr;
HazeDrawFn g_origMovieDraw = nullptr;
HazeDrawFn g_origCinemaScopeDraw = nullptr;
bool g_hazeAvailable = false;
std::atomic<bool> g_hazeOff{ true };
std::atomic<unsigned long long> g_lastMovieDrawMs{ 0 };
std::atomic<unsigned long long> g_lastCinemaScopeMs{ 0 };

void __fastcall hkBioHazeDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed)) {
        static bool s_logged = false;
        if (!s_logged) {
            s_logged = true;
            Log_Printf("FilterPatch: suppressed uBioHazeFilter::draw");
        }
        return;
    }
    if (g_origBioHazeDraw)
        g_origBioHazeDraw(self, edxUnused, arg);
}

void __fastcall hkHazeDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed)) {
        static bool s_logged = false;
        if (!s_logged) {
            s_logged = true;
            Log_Printf("FilterPatch: suppressed uHazeFilter::draw");
        }
        return;
    }
    if (g_origHazeDraw)
        g_origHazeDraw(self, edxUnused, arg);
}

void __fastcall hkVolumeNoiseDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed)) {
        static bool s_logged = false;
        if (!s_logged) {
            s_logged = true;
            Log_Printf("FilterPatch: suppressed uVolumeNoiseFilter::draw (heat wave / desert mirage)");
        }
        return;
    }
    if (g_origVolumeNoiseDraw)
        g_origVolumeNoiseDraw(self, edxUnused, arg);
}

void __fastcall hkNoiseFogDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed)) {
        static bool s_logged = false;
        if (!s_logged) {
            s_logged = true;
            Log_Printf("FilterPatch: suppressed uNoiseFogFilter::draw");
        }
        return;
    }
    if (g_origNoiseFogDraw)
        g_origNoiseFogDraw(self, edxUnused, arg);
}

void __fastcall hkDofDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed) && CameraRigHook_IsVrActive()) {
        static bool s_logged = false;
        if (!s_logged) {
            s_logged = true;
            Log_Printf("FilterPatch: suppressed uDOFFilter::draw (VR)");
        }
        return;
    }
    if (g_origDofDraw)
        g_origDofDraw(self, edxUnused, arg);
}

void __fastcall hkMotionBlurDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed) && CameraRigHook_IsVrActive()) {
        static bool s_logged = false;
        if (!s_logged) {
            s_logged = true;
            Log_Printf("FilterPatch: suppressed uMotionBlurFilter::draw (VR)");
        }
        return;
    }
    if (g_origMotionBlurDraw)
        g_origMotionBlurDraw(self, edxUnused, arg);
}

void __fastcall hkFishEyeDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed) && CameraRigHook_IsVrActive()) {
        static bool s_logged = false;
        if (!s_logged) {
            s_logged = true;
            Log_Printf("FilterPatch: suppressed uFishEyeFilter::draw (VR)");
        }
        return;
    }
    if (g_origFishEyeDraw)
        g_origFishEyeDraw(self, edxUnused, arg);
}

void __fastcall hkMovieDraw(void* self, void* edxUnused, void* arg)
{
    g_lastMovieDrawMs.store(GetTickCount64(), std::memory_order_relaxed);
    if (g_origMovieDraw)
        g_origMovieDraw(self, edxUnused, arg);
}

void __fastcall hkCinemaScopeDraw(void* self, void* edxUnused, void* arg)
{
    g_lastCinemaScopeMs.store(GetTickCount64(), std::memory_order_relaxed);
    // In VR, suppress RE5's black letterbox bars across top and bottom of cutscenes.
    if (CameraRigHook_IsVrActive())
        return;
    if (g_origCinemaScopeDraw)
        g_origCinemaScopeDraw(self, edxUnused, arg);
}

bool TryHookHazeFn(uintptr_t base, DWORD rva, const BYTE* expected, size_t expectedLen,
    void* detour, HazeDrawFn* outOrig, const char* name)
{
    void* target = reinterpret_cast<void*>(base + rva);
    if (std::memcmp(target, expected, expectedLen) != 0) {
        Log_Printf("FilterPatch: %s prologue mismatch at exe+%lX", name, rva);
        return false;
    }
    const MH_STATUS stCreate = MH_CreateHook(target, detour, reinterpret_cast<void**>(outOrig));
    if (stCreate != MH_OK && stCreate != MH_ERROR_ALREADY_CREATED) {
        Log_Printf("FilterPatch: MH_CreateHook(%s) failed -> %d", name, static_cast<int>(stCreate));
        return false;
    }
    const MH_STATUS stEnable = Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(target) : MH_EnableHook(target);
    if (stEnable != MH_OK && stEnable != MH_ERROR_ENABLED) {
        Log_Printf("FilterPatch: MH_EnableHook(%s) failed -> %d", name, static_cast<int>(stEnable));
        return false;
    }
    Log_Printf("FilterPatch: %s hooked at exe+%lX", name, rva);
    return true;
}

constexpr int kMaxDynFilters = 16;
HazeDrawFn g_dynOrigDraw[kMaxDynFilters] = {};
char g_dynFilterNames[kMaxDynFilters][64] = {};
bool g_dynSuppressedLogged[kMaxDynFilters] = {};
int g_dynFilterCount = 0;

template <int N>
void __fastcall hkDynFilterDraw(void* self, void* edxUnused, void* arg)
{
    if (g_hazeOff.load(std::memory_order_relaxed) && CameraRigHook_IsVrActive()) {
        if (!g_dynSuppressedLogged[N]) {
            g_dynSuppressedLogged[N] = true;
            Log_Printf("FilterPatch: suppressed dynamic %s::draw (VR)", g_dynFilterNames[N]);
        }
        return;
    }
    if (g_dynOrigDraw[N])
        g_dynOrigDraw[N](self, edxUnused, arg);
}

using DynDetourFn = void(__fastcall*)(void*, void*, void*);
constexpr DynDetourFn kDynDetours[kMaxDynFilters] = {
    &hkDynFilterDraw<0>,  &hkDynFilterDraw<1>,  &hkDynFilterDraw<2>,  &hkDynFilterDraw<3>,
    &hkDynFilterDraw<4>,  &hkDynFilterDraw<5>,  &hkDynFilterDraw<6>,  &hkDynFilterDraw<7>,
    &hkDynFilterDraw<8>,  &hkDynFilterDraw<9>,  &hkDynFilterDraw<10>, &hkDynFilterDraw<11>,
    &hkDynFilterDraw<12>, &hkDynFilterDraw<13>, &hkDynFilterDraw<14>, &hkDynFilterDraw<15>,
};

char AsciiLower(char c)
{
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

bool EqualsCI(const char* a, const char* b)
{
    if (!a || !b)
        return false;
    while (*a && *b) {
        if (AsciiLower(*a) != AsciiLower(*b))
            return false;
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

bool EndsWithCI(const char* str, const char* suffix)
{
    if (!str || !suffix)
        return false;
    const size_t sl = std::strlen(str);
    const size_t su = std::strlen(suffix);
    if (su > sl)
        return false;
    for (size_t i = 0; i < su; ++i) {
        if (AsciiLower(str[sl - su + i]) != AsciiLower(suffix[i]))
            return false;
    }
    return true;
}

bool SafeReadBytes(const void* addr, void* out, size_t len)
{
    if (!addr || reinterpret_cast<uintptr_t>(addr) < 0x10000)
        return false;
    __try {
        std::memcpy(out, addr, len);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

bool TryReadFilterDtiName(uintptr_t vtableAddr, uintptr_t textLo, uintptr_t textHi,
    uintptr_t modLo, uintptr_t modHi, char* outName, size_t outSize)
{
    uintptr_t fnGetDti = 0;
    if (!SafeReadBytes(reinterpret_cast<const void*>(vtableAddr + 0x10), &fnGetDti, sizeof(fnGetDti)))
        return false;
    if (fnGetDti < textLo || fnGetDti + 6 > textHi)
        return false;
    unsigned char stub[6] = {};
    if (!SafeReadBytes(reinterpret_cast<const void*>(fnGetDti), stub, sizeof(stub)))
        return false;
    // MT Framework getDTI(): mov eax, <dti>; ret
    if (stub[0] != 0xB8 || stub[5] != 0xC3)
        return false;
    uintptr_t dti = 0;
    std::memcpy(&dti, stub + 1, sizeof(dti));
    if (dti < modLo || dti + 8 > modHi)
        return false;
    uintptr_t namePtr = 0;
    if (!SafeReadBytes(reinterpret_cast<const void*>(dti + 4), &namePtr, sizeof(namePtr)))
        return false;
    if (namePtr < modLo || namePtr + 4 > modHi)
        return false;
    char buf[64] = {};
    if (!SafeReadBytes(reinterpret_cast<const void*>(namePtr), buf, sizeof(buf) - 1))
        return false;
    buf[sizeof(buf) - 1] = '\0';
    size_t len = 0;
    while (len < sizeof(buf) - 1 && buf[len] != '\0') {
        const unsigned char ch = static_cast<unsigned char>(buf[len]);
        const bool ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z')
            || (ch >= '0' && ch <= '9') || ch == '_' || ch == ':';
        if (!ok)
            return false;
        ++len;
    }
    if (len < 3 || len >= outSize)
        return false;
    std::memcpy(outName, buf, len + 1);
    return true;
}

bool IsFilterCandidateName(const char* name)
{
    return name && name[0] == 'u' && EndsWithCI(name, "Filter") && std::strchr(name, ':') == nullptr;
}

bool ShouldAutoSuppressFilter(const char* name)
{
    static const char* const kSuppressExact[] = {
        "uBioBlurFilter",
        "uBlurFilter",
        "uRadialBlurFilter",
        "uFeedbackBlurFilter",
        "uMultiRadialBlurFilter",
        "uTVNoiseFilter",
    };
    for (const char* target : kSuppressExact) {
        if (EqualsCI(name, target))
            return true;
    }
    return false;
}

int ScanAndHookExtraFilters(uintptr_t base)
{
    IMAGE_DOS_HEADER dos = {};
    if (!SafeReadBytes(reinterpret_cast<const void*>(base), &dos, sizeof(dos))
        || dos.e_magic != IMAGE_DOS_SIGNATURE)
        return 0;
    IMAGE_NT_HEADERS nt = {};
    if (!SafeReadBytes(reinterpret_cast<const void*>(base + dos.e_lfanew), &nt, sizeof(nt))
        || nt.Signature != IMAGE_NT_SIGNATURE)
        return 0;

    uintptr_t textLo = 0, textHi = 0;
    struct Range { uintptr_t lo, hi; };
    Range dataRanges[8] = {};
    int dataCount = 0;

    const uintptr_t secBase = base + dos.e_lfanew + sizeof(DWORD) + sizeof(IMAGE_FILE_HEADER) + nt.FileHeader.SizeOfOptionalHeader;
    const uintptr_t modLo = base;
    const uintptr_t modHi = base + nt.OptionalHeader.SizeOfImage;
    for (int i = 0; i < nt.FileHeader.NumberOfSections && i < 32; ++i) {
        IMAGE_SECTION_HEADER sec = {};
        if (!SafeReadBytes(reinterpret_cast<const void*>(secBase + i * sizeof(IMAGE_SECTION_HEADER)), &sec, sizeof(sec)))
            break;
        const uintptr_t sLo = base + sec.VirtualAddress;
        const uintptr_t sHi = sLo + sec.Misc.VirtualSize;
        if (sLo < modLo || sHi > modHi || sHi <= sLo)
            continue;
        if ((sec.Characteristics & IMAGE_SCN_MEM_EXECUTE) != 0 && textLo == 0) {
            textLo = sLo;
            textHi = sHi;
        }
        if ((sec.Characteristics & (IMAGE_SCN_MEM_READ | IMAGE_SCN_MEM_EXECUTE)) == IMAGE_SCN_MEM_READ
            && dataCount < 8) {
            dataRanges[dataCount++] = { sLo, sHi };
        }
    }
    if (!textLo || dataCount == 0)
        return 0;

    // Step 1: locate uHazeFilter::draw's vtable slot offset dynamically.
    const uintptr_t hazeDraw = base + kRvaHazeDraw;
    int drawSlotOff = -1;
    for (int r = 0; r < dataCount && drawSlotOff < 0; ++r) {
        for (uintptr_t p = dataRanges[r].lo; p + 4 <= dataRanges[r].hi; p += 4) {
            uintptr_t val = 0;
            if (!SafeReadBytes(reinterpret_cast<const void*>(p), &val, sizeof(val)) || val != hazeDraw)
                continue;
            for (int k = 0x14; k <= 0x60; k += 4) {
                if (p < dataRanges[r].lo + static_cast<uintptr_t>(k))
                    break;
                char nm[64] = {};
                if (TryReadFilterDtiName(p - k, textLo, textHi, modLo, modHi, nm, sizeof(nm))
                    && std::strcmp(nm, "uHazeFilter") == 0) {
                    drawSlotOff = k;
                    break;
                }
            }
            if (drawSlotOff >= 0)
                break;
        }
    }
    if (drawSlotOff < 0) {
        Log_Printf("FilterPatch: could not resolve filter draw vtable offset from uHazeFilter");
        return 0;
    }
    Log_Printf("FilterPatch: filter draw vtable slot offset = +0x%X", drawSlotOff);

    const uintptr_t knownAddrs[] = {
        base + kRvaBioHazeDraw,
        base + kRvaHazeDraw,
        base + kRvaVolumeNoiseDraw,
        base + kRvaNoiseFogDraw,
        base + kRvaDofDraw,
        base + kRvaMotionBlurDraw,
        base + kRvaFishEyeDraw,
        base + kRvaMovieDraw,
        base + kRvaCinemaScopeDraw,
    };

    uintptr_t seenDraw[64] = {};
    int seenCount = 0;
    int hooked = 0;

    for (int r = 0; r < dataCount; ++r) {
        for (uintptr_t vt = dataRanges[r].lo; vt + static_cast<uintptr_t>(drawSlotOff) + 4 <= dataRanges[r].hi; vt += 4) {
            char name[64] = {};
            if (!TryReadFilterDtiName(vt, textLo, textHi, modLo, modHi, name, sizeof(name)))
                continue;
            if (!IsFilterCandidateName(name))
                continue;

            uintptr_t drawAddr = 0;
            if (!SafeReadBytes(reinterpret_cast<const void*>(vt + drawSlotOff), &drawAddr, sizeof(drawAddr)))
                continue;
            if (drawAddr < textLo || drawAddr >= textHi)
                continue;

            bool dup = false;
            for (int s = 0; s < seenCount; ++s) {
                if (seenDraw[s] == drawAddr) {
                    dup = true;
                    break;
                }
            }
            if (dup)
                continue;
            if (seenCount < 64)
                seenDraw[seenCount++] = drawAddr;

            const unsigned long rva = static_cast<unsigned long>(drawAddr - base);
            Log_Printf("FilterPatch: discovered %s::draw at exe+%lX", name, rva);

            bool alreadyKnown = false;
            for (uintptr_t ka : knownAddrs) {
                if (ka == drawAddr) {
                    alreadyKnown = true;
                    break;
                }
            }
            if (alreadyKnown || !ShouldAutoSuppressFilter(name))
                continue;

            if (g_dynFilterCount >= kMaxDynFilters)
                continue;

            const int slot = g_dynFilterCount;
            std::memcpy(g_dynFilterNames[slot], name, sizeof(g_dynFilterNames[slot]));
            void* target = reinterpret_cast<void*>(drawAddr);
            const MH_STATUS stCreate = MH_CreateHook(target,
                reinterpret_cast<void*>(kDynDetours[slot]),
                reinterpret_cast<void**>(&g_dynOrigDraw[slot]));
            if (stCreate != MH_OK && stCreate != MH_ERROR_ALREADY_CREATED) {
                Log_Printf("FilterPatch: MH_CreateHook(dynamic %s) failed -> %d", name, static_cast<int>(stCreate));
                continue;
            }
            const MH_STATUS stEnable = Hooks_IsBatchHookInstall() ? MH_QueueEnableHook(target) : MH_EnableHook(target);
            if (stEnable != MH_OK && stEnable != MH_ERROR_ENABLED) {
                Log_Printf("FilterPatch: MH_EnableHook(dynamic %s) failed -> %d", name, static_cast<int>(stEnable));
                continue;
            }
            ++g_dynFilterCount;
            ++hooked;
            Log_Printf("FilterPatch: auto-hooked %s::draw at exe+%lX (slot %d)", name, rva, slot);
        }
    }
    return hooked;
}

void InstallHazeHooks()
{
    if (g_hazeAvailable)
        return;
    const MH_STATUS stInit = MH_Initialize();
    if (stInit != MH_OK && stInit != MH_ERROR_ALREADY_INITIALIZED) {
        Log_Printf("FilterPatch: MH_Initialize failed for haze hooks -> %d", static_cast<int>(stInit));
        return;
    }
    const uintptr_t base = reinterpret_cast<uintptr_t>(GetModuleHandleA(nullptr));
    if (!base)
        return;
    const bool okBio = TryHookHazeFn(base, kRvaBioHazeDraw, kBioHazePrologue, sizeof(kBioHazePrologue),
        reinterpret_cast<void*>(&hkBioHazeDraw), &g_origBioHazeDraw, "uBioHazeFilter::draw");
    const bool okHaze = TryHookHazeFn(base, kRvaHazeDraw, kHazePrologue, sizeof(kHazePrologue),
        reinterpret_cast<void*>(&hkHazeDraw), &g_origHazeDraw, "uHazeFilter::draw");
    const bool okVol = TryHookHazeFn(base, kRvaVolumeNoiseDraw, kVolumeNoisePrologue, sizeof(kVolumeNoisePrologue),
        reinterpret_cast<void*>(&hkVolumeNoiseDraw), &g_origVolumeNoiseDraw, "uVolumeNoiseFilter::draw");
    const bool okFog = TryHookHazeFn(base, kRvaNoiseFogDraw, kNoiseFogPrologue, sizeof(kNoiseFogPrologue),
        reinterpret_cast<void*>(&hkNoiseFogDraw), &g_origNoiseFogDraw, "uNoiseFogFilter::draw");
    const bool okDof = TryHookHazeFn(base, kRvaDofDraw, kDofPrologue, sizeof(kDofPrologue),
        reinterpret_cast<void*>(&hkDofDraw), &g_origDofDraw, "uDOFFilter::draw");
    const bool okMotion = TryHookHazeFn(base, kRvaMotionBlurDraw, kMotionBlurPrologue, sizeof(kMotionBlurPrologue),
        reinterpret_cast<void*>(&hkMotionBlurDraw), &g_origMotionBlurDraw, "uMotionBlurFilter::draw");
    const bool okFish = TryHookHazeFn(base, kRvaFishEyeDraw, kFishEyePrologue, sizeof(kFishEyePrologue),
        reinterpret_cast<void*>(&hkFishEyeDraw), &g_origFishEyeDraw, "uFishEyeFilter::draw");
    TryHookHazeFn(base, kRvaMovieDraw, kMoviePrologue, sizeof(kMoviePrologue),
        reinterpret_cast<void*>(&hkMovieDraw), &g_origMovieDraw, "uMovie::draw");
    TryHookHazeFn(base, kRvaCinemaScopeDraw, kCinemaScopePrologue, sizeof(kCinemaScopePrologue),
        reinterpret_cast<void*>(&hkCinemaScopeDraw), &g_origCinemaScopeDraw, "uCinemaScope::draw");
    const int dynHooked = ScanAndHookExtraFilters(base);
    g_hazeAvailable = okBio || okHaze || okVol || okFog || okDof || okMotion || okFish || (dynHooked > 0);
}
constexpr int kJumpOffset = 4;                                // the je opcode within kOriginal
constexpr BYTE kJmpShort = 0xEB;

bool g_verified = false;
bool g_filterOff = true; // default: filter removed (user, 2026-09-12); the menu puts the original look back

BYTE* Site()
{
    return reinterpret_cast<BYTE*>(GetModuleHandleA(nullptr)) + kRva;
}

void WriteJumpOpcode(BYTE value)
{
    BYTE* at = Site() + kJumpOffset;
    DWORD oldProtect = 0;
    VirtualProtect(at, 1, PAGE_EXECUTE_READWRITE, &oldProtect);
    *at = value;
    VirtualProtect(at, 1, oldProtect, &oldProtect);
    FlushInstructionCache(GetCurrentProcess(), at, 1);
}

} // namespace

void FilterPatch_Install()
{
    InstallHazeHooks();

    const BYTE* at = Site();
    BYTE patched[sizeof(kOriginal)];
    std::memcpy(patched, kOriginal, sizeof(patched));
    patched[kJumpOffset] = kJmpShort;
    g_verified = std::memcmp(at, kOriginal, sizeof(kOriginal)) == 0 ||
        std::memcmp(at, patched, sizeof(patched)) == 0;
    if (!g_verified) {
        Log_Printf("FilterPatch: exe+%lX holds %02X %02X %02X %02X %02X %02X, not the expected instructions - "
                   "the menu option will do nothing",
            kRva, at[0], at[1], at[2], at[3], at[4], at[5]);
        return;
    }
    WriteJumpOpcode(kJmpShort);
    Log_Printf("FilterPatch: RE5's colour filter removed (exe+%lX) - the menu can put the original look back", kRva + kJumpOffset);
}

// The menu replaced F10 (2026-09-13).
void FilterPatch_OnEndScene()
{
}

bool FilterPatch_IsAvailable()
{
    return g_verified;
}

bool FilterPatch_IsFilterRemoved()
{
    return g_verified && g_filterOff;
}

void FilterPatch_SetFilterRemoved(bool removed)
{
    if (!g_verified || removed == g_filterOff)
        return;
    g_filterOff = removed;
    WriteJumpOpcode(g_filterOff ? kJmpShort : kOriginal[kJumpOffset]);
    Log_Printf("FilterPatch: RE5's colour filter now %s", g_filterOff ? "OFF" : "ON");
}

bool FilterPatch_IsHazeAvailable()
{
    return g_hazeAvailable;
}

bool FilterPatch_IsHazeRemoved()
{
    return g_hazeAvailable && g_hazeOff.load(std::memory_order_relaxed);
}

void FilterPatch_SetHazeRemoved(bool removed)
{
    if (!g_hazeAvailable)
        return;
    const bool prev = g_hazeOff.exchange(removed, std::memory_order_relaxed);
    if (prev != removed)
        Log_Printf("FilterPatch: heat haze now %s", removed ? "OFF" : "ON");
}

bool FilterPatch_IsMoviePlaying()
{
    const unsigned long long ms = g_lastMovieDrawMs.load(std::memory_order_relaxed);
    return ms != 0 && (GetTickCount64() - ms) < 80ull;
}

bool FilterPatch_IsCinemaScopeActive()
{
    const unsigned long long ms = g_lastCinemaScopeMs.load(std::memory_order_relaxed);
    return ms != 0 && (GetTickCount64() - ms) < 80ull;
}
