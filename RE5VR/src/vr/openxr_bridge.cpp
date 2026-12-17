#include "openxr_bridge.h"
#include "../render/stereo_test.h"
#include "../hooks/camera_rig_hook.h"
#include "../render/mat3.h"
#include "../proxy/real_d3d9.h"
#include "../util/build_config.h"
#include "../util/log.h"
#include "d3d12_addon_bridge.h"
#include "../render/render_size.h"

#define XR_USE_PLATFORM_WIN32
#define XR_USE_GRAPHICS_API_D3D11
#include <windows.h>
#include <d3d11_4.h> // ID3D11Multithread - the base d3d11.h doesn't declare it
#include <dxgi.h>
#include <dxgi1_4.h> // IDXGIFactory4::EnumAdapterByLuid
#include <timeapi.h>
#include <tlhelp32.h> // is SteamVR actually running when it refuses us?
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#include "xr_input.h" // after openxr.h: its OpenXR half is only declared there

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

// ---- OpenXR session state -----------------------------------------------

bool g_xrModeEnabled = false;
bool g_xrInitAttempted = false;
bool g_xrInitialized = false;   // instance + system (Step A) resolved
// Session + swapchains built. Atomic since 2026-09-14: the submit thread tears
// the session down when VR is switched off, and the render thread reads this.
std::atomic<bool> g_xrSessionReady{ false };
bool g_xrSessionRunning = false; // xrBeginSession called, not yet xrEndSession'd
// VR switched on in the menu. The session outlives switching VR off (it is
// never torn down), so this is what everything else checks: with it off no
// head pose reaches the game and the headset is sent no image
// (2026-09-14: VR off used to keep head tracking and freeze the last image
// in the headset). Written by the render thread, read by the submit thread.
std::atomic<bool> g_xrOutputOn{ false };
// Swapchain rebuild handshake with the submit thread (see RebuildEyeSwapchains).
std::atomic<bool> g_submitPauseRequest{ false };
std::atomic<bool> g_submitPaused{ false };
// VR switched off: the submit thread ends and destroys the session, so the
// headset goes back to the runtime's own home instead of a black void. See
// StepSessionTeardown.
std::atomic<bool> g_sessionTeardownRequest{ false };
// Game closing: the submit thread stops for good (VRBridge_Shutdown).
std::atomic<bool> g_submitExit{ false };
std::atomic<bool> g_shuttingDown{ false };

XrInstance g_xrInstance = XR_NULL_HANDLE;
XrSystemId g_xrSystemId = XR_NULL_SYSTEM_ID;
XrSession g_xrSession = XR_NULL_HANDLE;
XrSpace g_xrLocalSpace = XR_NULL_HANDLE;

// XR_FB_display_refresh_rate: without this, the runtime silently picks
// whatever default rate it wants for an app that never asks - suspected
// (2026-07-29, see project memory) to be why xrWaitFrame settles into a
// ~20ms/45Hz cadence on this headset even though the headset's own system
// display is confirmed set to 90Hz. Loaded via xrGetInstanceProcAddr since
// extension entry points aren't guaranteed to be statically linkable.
bool g_displayRefreshRateExtSupported = false;
PFN_xrEnumerateDisplayRefreshRatesFB g_xrEnumerateDisplayRefreshRatesFB = nullptr;
PFN_xrGetDisplayRefreshRateFB g_xrGetDisplayRefreshRateFB = nullptr;
PFN_xrRequestDisplayRefreshRateFB g_xrRequestDisplayRefreshRateFB = nullptr;

// XR_EXT_performance_settings: 2026-07-29 adb logcat capture caught
// VirtualDesktop.Android (the on-device half of the VDXR runtime) explicitly
// calling xrPerfSettingsSetPerformanceLevelEXT(domain=cpu, level=sustained
// low) via this exact extension right at session start, held for the entire
// duration of a test that stayed capped at 22.22ms/45Hz - see project
// memory. This is the first direct, headset-OS-level evidence of a
// deliberate throttle, not inferred from timing. Testing whether RE5VR
// requesting a higher CPU level itself (as the OTHER connected OpenXR
// client) can override or coexist with VD's own "sustained low" default.
bool g_perfSettingsExtSupported = false;
PFN_xrPerfSettingsSetPerformanceLevelEXT g_xrPerfSettingsSetPerformanceLevelEXT = nullptr;

// XR_FB_body_tracking: Quest 3 inside-out upper body tracking extension.
bool g_bodyTrackingExtSupported = false;
bool g_systemSupportsBodyTracking = false;
PFN_xrCreateBodyTrackerFB g_xrCreateBodyTrackerFB = nullptr;
PFN_xrDestroyBodyTrackerFB g_xrDestroyBodyTrackerFB = nullptr;
PFN_xrLocateBodyJointsFB g_xrLocateBodyJointsFB = nullptr;
XrBodyTrackerFB g_xrBodyTracker = XR_NULL_HANDLE;

// What VDXR itself recommends per eye (queried via
// xrEnumerateViewConfigurationViews) - suspected 2026-07-29 to matter for
// the runtime's frame-pacing decision independent of measured performance.
// RE5VR's actual rendered content stays at g_eyeWidth/g_eyeHeight (half the
// game's fixed backbuffer - see CreateXrSessionAndSwapchains) regardless;
// only the swapchain's own allocated size changes to test this theory.
UINT g_recommendedEyeWidth = 0;
UINT g_recommendedEyeHeight = 0;

// 2026-07-29: tried XR_VIEW_CONFIGURATION_TYPE_PRIMARY_MONO here as a
// diagnostic (does the runtime's 45Hz cap depend on stereo/viewCount=2?) -
// VDXR rejected it outright with XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED
// at xrBeginSession, so the session never started at all. This runtime is
// stereo-only for this form factor; mono isn't a usable diagnostic path
// here. Reverted to STEREO - do not retry PRIMARY_MONO on this runtime.
constexpr XrViewConfigurationType kDiagnosticViewConfigType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;

constexpr int kEyeLeft = 0;
constexpr int kEyeRight = 1;
XrSwapchain g_xrSwapchain[2] = { XR_NULL_HANDLE, XR_NULL_HANDLE };
int64_t g_xrSwapchainFormat = 0; // chosen once at session creation, reused when the swapchains are rebuilt
std::vector<XrSwapchainImageD3D11KHR> g_xrSwapchainImages[2];

// Most recently located eye views (xrLocateViews), read by
// VRBridge_GetEyeViews - see openxr_bridge.h for why this replaces the old
// OpenVR bridge's separate head-delta/FOV-scale/toe-in getters.
bool g_haveEyeViews = false;
// ---- Rendered-pose ring (2026-09-12) -----------------------------------
// See openxr_bridge.h. Each xrLocateViews publish stamps an id and keeps the
// raw XrPosef/XrFovf pair; the render thread carries that id through to
// Present, where it lands on an addon slot; the submit thread reads it back
// so the pose it hands xrEndFrame is the one the pixels were drawn with.
// A ring rather than a single slot because the game can be several frames
// ahead of, or behind, the submit thread.
struct RenderedPose {
    XrPosef pose[2];
    XrFovf fov[2];
    double publishedMs;          // when this pose was located
    // When the game finished the frame drawn with this pose. Splits the age
    // at submit into the two halves that can be fixed separately: how long
    // the GAME took from pose to finished picture, and how long OUR pipeline
    // then took to get it into the headset (2026-09-16).
    std::atomic<double> presentedMs{ 0.0 };
    std::atomic<XRBridgePoseId> id{ 0 }; // written last: id != 0 means the entry is complete
};
constexpr size_t kPoseRingSize = 64;
static XrPosef s_lastGoodSubmitPose[2] = {};
static XrFovf s_lastGoodSubmitFov[2] = {};
static bool s_haveLastGoodSubmitPose = false;
RenderedPose g_poseRing[kPoseRingSize];
std::atomic<XRBridgePoseId> g_nextPoseId{ 1 };
std::atomic<XRBridgePoseId> g_currentPoseId{ 0 };
// Pose id the game rendered the image now sitting in each addon slot with.
std::atomic<XRBridgePoseId> g_slotPoseId[2] = {};

// ---- Direct submit (2026-09-12) ----------------------------------------
// Measured image age at submit was ~36 ms, and the biggest remaining cause is
// stage count. The game thread used to copy the addon's shared frame into a
// pair of eye textures, which the submit thread then copied into the OpenXR
// swapchain images: two GPU copies and an extra double-buffer between render
// and display. The addon bridge already takes two destination textures, so
// the submit thread can point it straight at the swapchain images and the
// eye textures disappear entirely.
//
// It also takes the game thread off the shared ID3D11DeviceContext, which is
// the contention that the copy-rate tuning was fighting all along.
//
// First attempt (2026-09-12) was WORSE than the staged path: 47/41 ms against
// 43/37/36, with the pose tag missing ~50% of frames and visible stutter
// while turning. Cause: the addon's read is non-blocking by design - if its
// fence says the previous read is unfinished it skips and tries again. On the
// game thread at 400 Hz a skip cost 2.5 ms; on the submit thread it costs a
// whole displayed frame, so the previous image is shown twice.
//
// Second attempt added a BOUNDED wait instead of skipping: still 45-48 ms
// against the staged path's 35-38, and it still hitched, though only while
// turning - a stale swapchain image looks identical when you are still.
//
// Third attempt fell back to the addon's other slot when the newest was not
// ready, so an untouched swapchain image would never be presented. That made
// it far worse: the camera stuck and the recentred forward direction ended up
// 180 degrees behind the user.
//
// FOURTH attempt, and the one that stands: DEFAULT ON. Every measurement
// above was taken at 40 fps on a laptop that turned out to be the bottleneck
// (Quadro M2200, rendering stereo and running NVENC at once). Once the frame
// rate was stable at 72, the user compared the two directly and found direct
// submit clearly smoother - same code, opposite verdict, because the whole
// difference is whether the addon has published before the submit thread
// needs it. On a GPU that keeps up it has, and the shorter path wins.
// Two things make this attempt different from the first three: the wait
// below is bounded rather than a skip, and a failed copy now submits the pose
// the acquired image actually holds (g_imagePoseId) instead of a fresh one.
// The third attempt's stuck camera is BELIEVED fixed by that second change,
// but it was never reproduced deliberately, so it is not proven. If it comes
// back, this is the first suspect.
std::atomic<bool> g_directAddonSubmit{ true };
// How long the submit thread may wait for the addon's GPU work rather than
// skip a frame. Bounded on purpose - see the header note on maxWaitMs.
constexpr double kDirectSubmitWaitMs = 5.0;
// Pose tagged per ADDON slot (the direct path's equivalent of g_slotPoseId).
std::atomic<XRBridgePoseId> g_addonSlotPoseId[2] = {};
// Which pose each SWAPCHAIN image currently holds. Runtimes hand out images
// in rotation, so when a copy fails the image we acquired already contains a
// frame from a few displays ago - this is how we tell the compositor which
// one, instead of claiming it is current and making it lurch.
constexpr size_t kMaxSwapchainImages = 8;
XRBridgePoseId g_imagePoseId[2][kMaxSwapchainImages] = {};
// Pose the frame the game just finished was rendered with, set at Present.
std::atomic<XRBridgePoseId> g_poseOfPresentedFrame{ 0 };
// Diagnostics for the submit thread's pose lookup.
// The two halves of the age at submit, so the wait can be attacked where it
// actually is: the game drawing, or our own path into the headset.
double g_ageGameSumMs = 0.0, g_ageGameWorstMs = 0.0;
double g_agePipeSumMs = 0.0, g_agePipeWorstMs = 0.0;
unsigned long long g_ageSplitCount = 0;

std::atomic<unsigned long long> g_poseHits{ 0 };
// Frames the game actually handed us, counted for the pacing line below.
std::atomic<unsigned long long> g_framesPresented{ 0 };
std::atomic<unsigned long long> g_poseMisses{ 0 };
// How stale the image is by the time it reaches the compositor, measured from
// when its pose was located. The user can see this directly: mouse look is 1:1
// on the desktop mirror and visibly late in the headset.
// Plain, not atomic: only the submit thread accumulates these and only the
// submit thread reports them.
double g_frameAgeSumMs = 0.0;
unsigned long long g_frameAgeCount = 0;
double g_frameAgeWorstMs = 0.0;

// What the in-game menu's Status page shows (2026-09-13). Strings are written
// once at init, before anything reads them; numbers are atomics.
char g_statusRuntimeName[128] = "";
char g_statusSystemName[128] = "";
std::atomic<float> g_statusPredictedPeriodMs{ 0.0f };
// The refresh rate the headset agreed to, and whether the runtime is actually
// pacing us at a good fraction of it (2026-09-17). Virtual Desktop's
// Synchronous Spacewarp locks a session to half rate and invents the frames in
// between, and with no depth layer from us those invented frames can only guess
// at parallax - which is the head-turn judder the whole hunt was about. We
// submit at the headset's own rate whatever the game manages, so the runtime's
// help costs real frames and gives back guesses. Worth saying out loud.
std::atomic<float> g_requestedRefreshHz{ 0.0f };
std::atomic<bool> g_runtimeHalvingUs{ false };
std::atomic<float> g_statusImageAgeMs{ 0.0f };
std::atomic<float> g_statusSubmitHz{ 0.0f };
// Menu requests for VR on/off, consumed on the render thread in OnEndScene.
// 0 = none, 1 = on, 2 = off.
std::atomic<int> g_xrModeRequest{ 0 };

// Multiplies the head's rotation before it reaches anything: 1.0 is honest
// 1:1, higher means a smaller neck turn covers more world. Page Up / Page
// Down tune it live.
std::atomic<float> g_headRotationGain{ 1.0f };
constexpr float kHeadGainStep = 0.1f;
constexpr float kHeadGainMin = 0.5f;
constexpr float kHeadGainMax = 3.0f;

// Milliseconds of head-rotation prediction. Unlike gain, this scales
// VELOCITY, not displacement: it pushes the view ahead only while you are
// actually turning and contributes exactly nothing once you stop, which is
// why it can cancel drag without the overshoot-at-the-end that gain causes.
// Home / End tune it; 0 is off.
std::atomic<float> g_headPredictMs{ 0.0f };
constexpr float kHeadPredictStep = 5.0f;
constexpr float kHeadPredictMax = 60.0f;

struct HeadPredictState {
    Mat3 last;
    double lastMs;
    float omega[3]; // smoothed angular velocity, radians per millisecond
    bool valid;
};
HeadPredictState g_headPredict[2] = {};
// How hard to smooth the velocity estimate. A single-step difference is far
// too noisy to extrapolate 25+ ms from - that noise WAS the jitter that
// capped how much prediction was usable.
constexpr float kHeadOmegaSmoothing = 0.25f;

// High-resolution milliseconds. GetTickCount64 ticks every ~15.6 ms while
// poses arrive every ~11, so it quantised the step to 0 / 15.6 / 31.2 and made
// the extrapolation factor swing between half and double every publish.
double NowMillis()
{
    static LARGE_INTEGER freq = {};
    if (!freq.QuadPart)
        QueryPerformanceFrequency(&freq);
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    return static_cast<double>(now.QuadPart) * 1000.0 / static_cast<double>(freq.QuadPart);
}

// Splits the age of a submitted image in two: how long the GAME took to turn
// that pose into a finished picture, and how long OUR path then took to get
// it to the runtime. One of those two owns the 50 to 90 ms that testers feel
// as judder while turning, and they are fixed in completely different places.
void NoteAgeSplit(const RenderedPose& entry, double submittedMs)
{
    const double presented = entry.presentedMs.load(std::memory_order_acquire);
    if (presented <= 0.0)
        return;
    const double gameMs = presented - entry.publishedMs;
    const double pipeMs = submittedMs - presented;
    if (gameMs < 0.0 || pipeMs < 0.0 || gameMs > 1000.0 || pipeMs > 1000.0)
        return;
    g_ageGameSumMs += gameMs;
    g_agePipeSumMs += pipeMs;
    if (gameMs > g_ageGameWorstMs)
        g_ageGameWorstMs = gameMs;
    if (pipeMs > g_agePipeWorstMs)
        g_agePipeWorstMs = pipeMs;
    ++g_ageSplitCount;
}

void Mat3ToAxisAngle(const Mat3& m, float axis[3], float* angle)
{
    float c = (m.m[0] + m.m[4] + m.m[8] - 1.0f) * 0.5f;
    if (c > 1.0f)
        c = 1.0f;
    if (c < -1.0f)
        c = -1.0f;
    *angle = std::acos(c);
    const float s = std::sin(*angle);
    if (*angle < 1e-5f || std::fabs(s) < 1e-6f) {
        axis[0] = axis[1] = 0.0f;
        axis[2] = 1.0f;
        *angle = 0.0f;
        return;
    }
    axis[0] = (m.m[7] - m.m[5]) / (2.0f * s);
    axis[1] = (m.m[2] - m.m[6]) / (2.0f * s);
    axis[2] = (m.m[3] - m.m[1]) / (2.0f * s);
}

Mat3 AxisAngleToMat3(const float axis[3], float angle)
{
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    const float t = 1.0f - c;
    const float x = axis[0], y = axis[1], z = axis[2];
    Mat3 r{};
    r.m[0] = c + x * x * t;
    r.m[1] = x * y * t - z * s;
    r.m[2] = x * z * t + y * s;
    r.m[3] = y * x * t + z * s;
    r.m[4] = c + y * y * t;
    r.m[5] = y * z * t - x * s;
    r.m[6] = z * x * t - y * s;
    r.m[7] = z * y * t + x * s;
    r.m[8] = c + z * z * t;
    return r;
}

// Scale a rotation by converting to axis-angle, multiplying the angle, and
// rebuilding it (Rodrigues). Scaling the matrix entries directly would not
// produce a rotation at all. Row-major, rows = right/up/forward, matching
// XRBridgeEyeView::rotationDelta.
Mat3 ScaleRotation(const Mat3& m, float gain)
{
    float c = (m.m[0] + m.m[4] + m.m[8] - 1.0f) * 0.5f;
    if (c > 1.0f)
        c = 1.0f;
    if (c < -1.0f)
        c = -1.0f;
    const float angle = std::acos(c);
    const float s = std::sin(angle);
    if (angle < 1e-4f || std::fabs(s) < 1e-6f)
        return m; // no meaningful rotation to scale, and the axis is unstable

    const float ax = (m.m[7] - m.m[5]) / (2.0f * s);
    const float ay = (m.m[2] - m.m[6]) / (2.0f * s);
    const float az = (m.m[3] - m.m[1]) / (2.0f * s);

    const float na = angle * gain;
    const float nc = std::cos(na);
    const float ns = std::sin(na);
    const float t = 1.0f - nc;

    Mat3 r{};
    r.m[0] = nc + ax * ax * t;
    r.m[1] = ax * ay * t - az * ns;
    r.m[2] = ax * az * t + ay * ns;
    r.m[3] = ay * ax * t + az * ns;
    r.m[4] = nc + ay * ay * t;
    r.m[5] = ay * az * t - ax * ns;
    r.m[6] = az * ax * t - ay * ns;
    r.m[7] = az * ay * t + ax * ns;
    r.m[8] = nc + az * az * t;
    return r;
}

XRBridgeEyeView g_eyeViews[2] = {};
XRBridgeHandSnapshot g_eyeViewHands[2] = {};
// Written by the XR submit thread, read by the render thread: a pose must
// be copied in or out whole, never half of one frame and half of the next.
SRWLOCK g_eyeViewsLock = SRWLOCK_INIT;
// The pose these views came from, written under the lock above with them.
XRBridgePoseId g_eyeViewsPoseId = 0;
// The yaw-only recentre reference, rows = right/up/forward in the runtime's
// own tracking space. Same lock, same reason. See VRBridge_GetTrackingFrame.
float g_trackingFrame[9] = {};
bool g_haveTrackingFrame = false;
XRBridgeUpperBodyPose g_upperBodyPose = {};

// Per-eye orientation reference, captured once per eye the first time a
// valid view is located after XR mode is (re-)enabled - same recenter-on-
// enable pattern the old OpenVR bridge used for its single shared head
// delta (see g_haveHmdReference/g_hmdReference in the old
// openvr_bridge.cpp), just tracked per eye here since OpenXR hands back
// two independent eye orientations rather than one head pose. Using a
// PER-EYE reference (not one shared reference applied to both eyes) means
// any real per-eye toe-in the runtime reports is preserved in the
// resulting delta, rather than being cancelled out.
bool g_haveEyeReference[2] = { false, false };
Mat3 g_eyeReference[2] = { Mat3Identity(), Mat3Identity() };

// ---- Recenter and yaw-only references (2026-09-13) ----------------------
// Testers asked for a "reset view". The reference above was only ever
// captured when XR mode turned on, so the only way to recenter was F7 off and
// on - tearing the whole session down. A request now just clears the
// references and the next usable pose re-captures them.
//
// The capture is also YAW ONLY now, for recenter and F7 alike. It used to take
// the head's full orientation, so if you were looking slightly down or had
// your head tilted when you pressed F7, that tilt became "level" for the rest
// of the session - a world subtly pitched or rolled against gravity, the kind
// of wrongness nobody can name. A recenter should only change which way is
// forward; up and down stay tied to the tracking space, which is gravity-
// aligned. So the reference is the head's forward flattened onto the ground,
// true up, and the right that completes them.
//
// Convention (checked against QuaternionToMat3): rows are the head's Right,
// Up and Forward axes in world space, Forward being OpenXR's -Z, and
// Forward = Up x Right, so Right = Forward x Up.
// Note this is NOT Mat3Identity(): with Forward along -Z the rows form a
// determinant -1 basis, exactly as QuaternionToMat3 produces for a real pose -
// which is what makes delta = now * transpose(reference) a proper rotation.
// Dynamic frame-pacing sync between the XR submit thread and game render thread.
std::atomic<int> g_xrSessionState{ XR_SESSION_STATE_UNKNOWN };
SRWLOCK g_xrTickLock = SRWLOCK_INIT;
CONDITION_VARIABLE g_xrTickCv = CONDITION_VARIABLE_INIT;
std::atomic<uint64_t> g_xrFrameSeq{ 0 };
std::atomic<bool> g_xrShouldRender{ false };

void SignalXrFrameTick(bool incrementSeq)
{
    AcquireSRWLockExclusive(&g_xrTickLock);
    if (incrementSeq)
        g_xrFrameSeq.fetch_add(1, std::memory_order_release);
    ReleaseSRWLockExclusive(&g_xrTickLock);
    WakeAllConditionVariable(&g_xrTickCv);
}
std::atomic<float> g_nominalPeriodMs{ 0.0f };
float g_periodRing[9] = {};
int g_periodRingPos = 0;
int g_periodRingCount = 0;

// SteamVR dashboard / OVRAS STAGE-offset compensation state.
struct DashCompState {
    bool active = false;
    Mat3 q = Mat3Identity();
    float visOrigin[3] = {};
    float focusOrigin[3] = {};
};
SRWLOCK g_dashCompLock = SRWLOCK_INIT;
DashCompState g_dashCompPublished = {};

// Submit-thread-only tracking for dashboard STAGE shift & restoration.
bool g_havePrevRaw = false;
bool g_havePrevRawPos = false;
Mat3 g_prevRawYawRef = Mat3Identity();
float g_prevRawPos[3] = {};
bool g_dashCompActive = false;
Mat3 g_dashCompQ = Mat3Identity();
float g_dashVisPosOrigin[3] = {};
float g_dashFocusPosOrigin[3] = {};
Mat3 g_lastCompYawRef = Mat3Identity();
float g_lastCompPos[3] = {};
ULONGLONG g_dashReturnFocusedMs = 0;

// Pending OpenXR LOCAL reference space recenter (Steam menu button hold).
bool g_pendingSystemRecenter = false;
XrTime g_pendingSystemRecenterTime = 0;
ULONGLONG g_pendingSystemRecenterMs = 0;
int g_pendingSystemRecenterDelayFrames = 0;

float YawAngleDiffDeg(const Mat3& a, const Mat3& b)
{
    float d = a.m[6] * b.m[6] + a.m[8] * b.m[8];
    if (d > 1.0f) d = 1.0f;
    if (d < -1.0f) d = -1.0f;
    return std::acos(d) * 57.2957795f;
}

float HorizDist2D(const float a[3], const float b[3])
{
    const float dx = a[0] - b[0];
    const float dz = a[2] - b[2];
    return std::sqrt(dx * dx + dz * dz);
}

float Dist3D(const float a[3], const float b[3])
{
    const float dx = a[0] - b[0];
    const float dy = a[1] - b[1];
    const float dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void ApplyDashCompTransform(const DashCompState& s, float pos[3], float rot[9])
{
    if (!s.active)
        return;
    if (pos) {
        const float dp[3] = {
            pos[0] - s.visOrigin[0],
            pos[1] - s.visOrigin[1],
            pos[2] - s.visOrigin[2]
        };
        for (int c = 0; c < 3; ++c) {
            pos[c] = s.focusOrigin[c]
                + dp[0] * s.q.m[0 * 3 + c]
                + dp[1] * s.q.m[1 * 3 + c]
                + dp[2] * s.q.m[2 * 3 + c];
        }
    }
    if (rot) {
        Mat3 m{};
        std::memcpy(m.m, rot, sizeof(m.m));
        const Mat3 out = Mat3Multiply(m, s.q);
        std::memcpy(rot, out.m, sizeof(out.m));
    }
}

void ResetDashboardCompensation()
{
    g_havePrevRaw = false;
    g_havePrevRawPos = false;
    g_prevRawYawRef = Mat3Identity();
    std::memset(g_prevRawPos, 0, sizeof(g_prevRawPos));
    g_dashCompActive = false;
    g_dashCompQ = Mat3Identity();
    std::memset(g_dashVisPosOrigin, 0, sizeof(g_dashVisPosOrigin));
    std::memset(g_dashFocusPosOrigin, 0, sizeof(g_dashFocusPosOrigin));
    g_lastCompYawRef = Mat3Identity();
    std::memset(g_lastCompPos, 0, sizeof(g_lastCompPos));
    g_dashReturnFocusedMs = 0;

    AcquireSRWLockExclusive(&g_dashCompLock);
    g_dashCompPublished = {};
    ReleaseSRWLockExclusive(&g_dashCompLock);
}

std::atomic<bool> g_recenterRequested{ false };

Mat3 YawOnlyReference(const Mat3& head)
{
    float f[3] = { head.m[6], 0.0f, head.m[8] };
    float len = std::sqrt(f[0] * f[0] + f[2] * f[2]);
    const float upY = head.m[4];
    if (len < 0.50f || upY < 0.50f) {
        // Looking steeply up/down or past 90 degrees (where upY <= 0 and forward inverts):
        // take horizontal forward from the pitch-invariant Right axis (Forward = Up x Right).
        const float r[3] = { head.m[0], 0.0f, head.m[2] };
        const float rl = std::sqrt(r[0] * r[0] + r[2] * r[2]);
        if (rl < 1e-4f)
            return QuaternionToMat3(0.0f, 0.0f, 0.0f, 1.0f); // same convention as a captured pose
        // Up x Right = (0,1,0) x (rx,0,rz) = (rz, 0, -rx)
        f[0] = r[2] / rl;
        f[2] = -r[0] / rl;
    } else {
        f[0] /= len;
        f[2] /= len;
    }
    Mat3 out = Mat3Identity();
    // Right = Forward x Up = (fx,0,fz) x (0,1,0) = (-fz, 0, fx)
    out.m[0] = -f[2];
    out.m[1] = 0.0f;
    out.m[2] = f[0];
    out.m[3] = 0.0f;
    out.m[4] = 1.0f;
    out.m[5] = 0.0f;
    out.m[6] = f[0];
    out.m[7] = 0.0f;
    out.m[8] = f[2];
    return out;
}

// Sticky "has this XR session ever actually completed a real frame" latch.
// The first several hundred frames after xrBeginSession reliably fail
// xrEndFrame with XR_ERROR_POSE_INVALID (normal/expected, tracking not
// locked yet - see openxr_bridge.h) - and during that exact window,
// xrLocateViews has been observed to report viewStateFlags claiming BOTH
// ORIENTATION_VALID and ORIENTATION_TRACKED anyway. Neither the flags nor
// a quaternion-magnitude sanity check (both tried first, 2026-07-28)
// caught this reliably - the runtime's own signals aren't trustworthy
// this early.
//
// NOT sufficient by itself, though (confirmed 2026-07-28 via delta-angle
// diagnostic logging): the first successful xrEndFrame does NOT mean the
// orientation data has actually settled - real captured deltas right
// after the latch flipped true jumped to 136 degrees on the very next
// frame, then oscillated in the 2.5-11.5 degree range for at least
// another ~15 frames before the log window ran out. That jitter, applied
// to the render every frame, is very likely the observed "screen shake" -
// and whichever moment the per-eye reference happens to be captured
// during that unstable window becomes a permanently-wrong baseline,
// which reads as the "cockeyed eye" bug. See g_framesSincePoseLock below,
// which requires the pose to additionally sit still for a while past this
// latch before it's trusted enough to capture as a reference.
bool g_xrPoseLocked = false;

// Frames elapsed since g_xrPoseLocked first flipped true (0 until then,
// then increments once per frame forever after) - see g_xrPoseLocked's
// comment for why the latch alone isn't enough. kPoseSettleFrames is a
// generous multiple of the ~15-20 frames of observed post-lock jitter.
// Until this reaches the threshold, orientation is treated exactly like
// "no reference yet" (report identity - see the poseUsable gate below),
// so the render shows zero head rotation (flat/still) rather than the
// raw jitter during this window, instead of trying to filter/smooth it.
int g_framesSincePoseLock = 0;
constexpr int kPoseSettleFrames = 90;

// Per-eye counter of how many post-recenter deltas have been diagnostic-
// logged this XR session - see the log call inside XrSubmitThreadProc.
int g_deltaLogCount[2] = { 0, 0 };

// 2026-07-29 diagnostic (user-suggested workload-sensitivity theory): tests
// whether the runtime's predictedDisplayPeriod cap (11.11ms -> 22.22ms the
// instant real content starts flowing, see project memory) is triggered by
// the actual COST of producing a real projection layer, or merely by
// submitting ANY projection layer at all regardless of cost. For the first
// kPlaceholderModeFrames real frames after pose lock, the per-eye swapchain
// image is cleared to a solid color (ClearRenderTargetView) instead of
// receiving the real CopySubresourceRegion from game content - layerCount
// is still 1, pose/FOV are still real and current, only the one step that
// costs anything (the cross-API pixel copy) is skipped. If
// predictedDisplayPeriod stays at 11.11ms during this window, the runtime
// IS workload-sensitive and the next question is what specifically about
// our real copy reads as "expensive". If it still flips to 22.22ms with a
// blank layer, that's a clean refutation - the cap is tied to submitting a
// real projection layer at all, not its cost. Disposable diagnostic, same
// pattern as kDiagnosticViewConfigType above - revert
// kDiagnosticPlaceholderMode to false (or delete this block) once the
// result is known.
constexpr bool kDiagnosticPlaceholderMode = false;
constexpr int kPlaceholderModeFrames = 300;
int g_realContentFrameCount = 0;
bool g_placeholderModeEverActive = false;

// EVERY FAILURE BEFORE THE INSTANCE EXISTS PRINTED A BARE NUMBER
// (2026-09-28, from a SteamVR log reading "XrResult(-13)").
//
// xrResultToString needs an instance, and the most important failure we
// have - xrCreateInstance itself - is precisely the one where there is not
// one. So every remote report of a runtime refusing us arrived as a number
// nobody could act on. These are the codes that can reach us that early.
const char* XrResultNameEarly(XrResult r)
{
    switch (r) {
    case XR_ERROR_VALIDATION_FAILURE: return "XR_ERROR_VALIDATION_FAILURE";
    case XR_ERROR_RUNTIME_FAILURE: return "XR_ERROR_RUNTIME_FAILURE";
    case XR_ERROR_OUT_OF_MEMORY: return "XR_ERROR_OUT_OF_MEMORY";
    case XR_ERROR_API_VERSION_UNSUPPORTED: return "XR_ERROR_API_VERSION_UNSUPPORTED";
    case XR_ERROR_INITIALIZATION_FAILED: return "XR_ERROR_INITIALIZATION_FAILED";
    case XR_ERROR_FUNCTION_UNSUPPORTED: return "XR_ERROR_FUNCTION_UNSUPPORTED";
    case XR_ERROR_FEATURE_UNSUPPORTED: return "XR_ERROR_FEATURE_UNSUPPORTED";
    case XR_ERROR_EXTENSION_NOT_PRESENT: return "XR_ERROR_EXTENSION_NOT_PRESENT";
    case XR_ERROR_LIMIT_REACHED: return "XR_ERROR_LIMIT_REACHED";
    case XR_ERROR_SIZE_INSUFFICIENT: return "XR_ERROR_SIZE_INSUFFICIENT";
    case XR_ERROR_HANDLE_INVALID: return "XR_ERROR_HANDLE_INVALID";
    case XR_ERROR_INSTANCE_LOST: return "XR_ERROR_INSTANCE_LOST";
    case XR_ERROR_SYSTEM_INVALID: return "XR_ERROR_SYSTEM_INVALID";
    case XR_ERROR_FORM_FACTOR_UNSUPPORTED: return "XR_ERROR_FORM_FACTOR_UNSUPPORTED";
    case XR_ERROR_FORM_FACTOR_UNAVAILABLE: return "XR_ERROR_FORM_FACTOR_UNAVAILABLE";
    case XR_ERROR_API_LAYER_NOT_PRESENT: return "XR_ERROR_API_LAYER_NOT_PRESENT";
    case XR_ERROR_GRAPHICS_DEVICE_INVALID: return "XR_ERROR_GRAPHICS_DEVICE_INVALID";
    case XR_ERROR_GRAPHICS_REQUIREMENTS_CALL_MISSING: return "XR_ERROR_GRAPHICS_REQUIREMENTS_CALL_MISSING";
    case XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED: return "XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED";
    default: return nullptr;
    }
}

const char* XrResultName(XrResult r)
{
    static char buf[XR_MAX_RESULT_STRING_SIZE];
    if (g_xrInstance != XR_NULL_HANDLE && XR_SUCCEEDED(xrResultToString(g_xrInstance, r, buf)))
        return buf;
    if (const char* known = XrResultNameEarly(r))
        return known;
    _snprintf_s(buf, sizeof(buf), _TRUNCATE, "XrResult(%d)", static_cast<int>(r));
    return buf;
}

// Whether a named executable is running right now. Used only to say, in the
// log, whether SteamVR was actually up at the moment its runtime refused us
// - which is the difference between "the user started it too late" and "it
// was running and said no anyway", two entirely different bugs that have
// looked identical in every report so far.
bool ProcessIsRunning(const char* exeName)
{
    HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    if (snap == INVALID_HANDLE_VALUE)
        return false;
    PROCESSENTRY32 pe{};
    pe.dwSize = sizeof(pe);
    bool found = false;
    for (BOOL ok = Process32First(snap, &pe); ok && !found; ok = Process32Next(snap, &pe)) {
        if (_stricmp(pe.szExeFile, exeName) == 0)
            found = true;
    }
    CloseHandle(snap);
    return found;
}

// ---- D3D9<->D3D11 pixel pipeline (UNCHANGED from the OpenVR bridge) -----
//
// None of this is OpenVR/OpenXR-specific - it's the unavoidable classic-
// D3D9-device CPU readback path (RE5's IDirect3DDevice9 can't produce
// cross-process/cross-API shared surfaces directly; only a D3D9Ex device
// can). fear-vr's own docs/M2-D3D9-BRIDGE.md independently arrived at the
// identical technique for the identical reason - ported near-verbatim from
// the old openvr_bridge.cpp. What DOES change (below, in the OpenXR-
// specific section) is only the final step: instead of opening the shared
// D3D9Ex texture with a throwaway second D3D11 device and calling
// vr::VRCompositor()->Submit(), the SAME D3D11 device that owns the OpenXR
// session opens it, and a CopyResource lands it directly in an acquired
// swapchain image.

bool g_bridgeReady = false;
UINT g_eyeWidth = 0;
UINT g_eyeHeight = 0;
D3DFORMAT g_backbufferFormat = D3DFMT_UNKNOWN;

HWND g_bridgeWindow = nullptr;
IDirect3D9Ex* g_bridgeD3D9 = nullptr;
IDirect3DDevice9Ex* g_bridgeDevice = nullptr;

// 2026-07-29: double-buffered per eye (2 slots) instead of one shared
// texture per eye - closes a real gap vs fear-vr's own architecture (their
// AD-004: a versioned multi-slot ring specifically so the writer, this
// game's own render thread, and the reader, the XR submit path, never
// touch the same resource at the same time, and neither one blocks the
// other - a plain mutex was explicitly rejected by them for that reason,
// see docs/ARCHITECTURE.md). Slot index [0] or [1], selected by
// g_eyeFrontIndex (atomic, written by the producer after a slot is fully
// written, read by the consumer before it copies) - the producer always
// writes into the OTHER slot from whatever's currently front, so the
// consumer's in-progress read of the front slot is never touched.
IDirect3DTexture9* g_bridgeLeftTex[2] = { nullptr, nullptr };
IDirect3DTexture9* g_bridgeRightTex[2] = { nullptr, nullptr };
IDirect3DSurface9* g_bridgeLeftSurf[2] = { nullptr, nullptr };
IDirect3DSurface9* g_bridgeRightSurf[2] = { nullptr, nullptr };
HANDLE g_leftSharedHandle[2] = { nullptr, nullptr };
HANDLE g_rightSharedHandle[2] = { nullptr, nullptr };
IDirect3DSurface9* g_bridgeLeftSysMem = nullptr;
IDirect3DSurface9* g_bridgeRightSysMem = nullptr;

// Which slot is safe for the submit path to read, per eye - the producer
// (CopyHalfToEye's caller) publishes a new front index only after fully
// finishing a write into the other slot. g_eyeGeneration lets the submit
// path detect (and count, matching fear-vr's own reusedFrames_ diagnostic)
// when it's about to resubmit the same image it already sent last time,
// rather than genuinely new content.
std::atomic<int> g_eyeFrontIndex[2] = { 0, 0 };
std::atomic<UINT64> g_eyeGeneration[2] = { 0, 0 };
// The generation the submit thread has actually consumed. Producing faster
// than this is pure waste - see ShouldCopyThisCall.
std::atomic<UINT64> g_eyeConsumedGeneration[2] = { 0, 0 };
// Whether the producer waits for the submit thread to take the previous frame
// before making another. On: fewer wasted copies and no context thrash. Off:
// always keep the freshest possible image, at the cost of contention. Insert
// toggles it, because it is a prime suspect in the measured 64 ms image age.
std::atomic<bool> g_waitForConsumer{ false };

IDirect3DSurface9* g_gameLeftCrop = nullptr;
IDirect3DSurface9* g_gameRightCrop = nullptr;
IDirect3DSurface9* g_gameLeftSysMem = nullptr;
IDirect3DSurface9* g_gameRightSysMem = nullptr;

// The ONE D3D11 device for this whole bridge - created on the adapter
// OpenXR itself requires (xrGetD3D11GraphicsRequirementsKHR), and used
// both as the XR session's graphics binding AND to open the D3D9Ex shared
// eye textures. Unlike the OpenVR version, no second/throwaway D3D11
// device is needed - the swapchain images already live on this same
// device, so CopyResource works directly with no further interop.
ID3D11Device* g_d3d11Device = nullptr;
ID3D11DeviceContext* g_d3d11Context = nullptr;
ID3D11Texture2D* g_d3d11LeftTex[2] = { nullptr, nullptr };
ID3D11Texture2D* g_d3d11RightTex[2] = { nullptr, nullptr };

// 2026-09-10: when dgVoodoo2's D3D12 backend + SampleAddon.dll addon are
// active (see d3d12_addon_bridge.h/.cpp), g_d3d11LeftTex/RightTex above
// are filled directly from the addon's shared D3D12 frame via
// CopySubresourceRegion - the ENTIRE D3D9 bridge-device/shared-surface
// machinery below (g_bridgeDevice, g_bridgeLeftTex/RightTex,
// g_gameLeftCrop/RightCrop, CopyHalfToEye's whole CPU-readback chain) is
// skipped for this path (see EnsureBridgeReady/VRBridge_OnEndScene's
// branches on this flag). This exists because that D3D9-level shared-
// texture mechanism is hard-rejected by dgVoodoo2 (D3DERR_INVALIDCALL,
// see re5vr_project memory) - it only ever worked against the real
// system d3d9.dll. g_addonFrameFormat is discovered from the addon's
// actual source texture (not assumed) and used both for the OpenXR
// swapchain format search and for creating g_d3d11LeftTex/RightTex in
// the matching format in this path.
bool g_usingD3D12AddonPath = false;
DXGI_FORMAT g_addonFrameFormat = DXGI_FORMAT_UNKNOWN;

// Legacy budget, still referenced as ScopedTimer's default fallback when
// no explicit budget/bool is passed - no call site actually relies on the
// default anymore (every timer in this file now passes either an explicit
// budget pointer or the periodic bool gate - see ScopedTimer's bool
// constructor). A fixed budget was tried first for every timer added
// during this framerate investigation (CopyHalfToEye's CPU pipeline, the
// submit thread's swapchain sequence, PumpXrEvents/xrBeginFrame/
// xrLocateViews) and each one quietly went silent after its budget ran
// out within the first ~1-2 seconds of a session - meaning every
// "everything is fast" conclusion drawn from that data only covered
// session startup, never real steady-state operation. The periodic bool
// gate (log every 30th call, forever) replaced all of them for exactly
// this reason.
int g_timingLogsRemaining = 20;

struct ScopedTimer {
    const char* name;
    LARGE_INTEGER start;
    LARGE_INTEGER freq;
    bool active;
    int* budget; // nullptr = use the legacy externally-managed g_timingLogsRemaining

    explicit ScopedTimer(const char* n, int* budgetCounter = nullptr)
        : name(n), active(budgetCounter ? (*budgetCounter > 0) : (g_timingLogsRemaining > 0)), budget(budgetCounter)
    {
        if (active) {
            QueryPerformanceFrequency(&freq);
            QueryPerformanceCounter(&start);
        }
    }

    // Non-exhausting variant: caller decides per-call whether to log (e.g.
    // "every 30th iteration"), forever, instead of spending a fixed budget.
    // The budget-based constructor above was found (2026-07-28 night) to
    // have quietly stopped producing any data after the first ~1-2 seconds
    // of a session once its budget ran out - meaning every "everything is
    // fast" conclusion drawn from it only ever covered session startup, not
    // real steady-state operation deep into a test. This is the fix.
    ScopedTimer(const char* n, bool forceActive) : name(n), active(forceActive), budget(nullptr)
    {
        if (active) {
            QueryPerformanceFrequency(&freq);
            QueryPerformanceCounter(&start);
        }
    }

    ~ScopedTimer()
    {
        if (!active)
            return;
        LARGE_INTEGER end;
        QueryPerformanceCounter(&end);
        const double ms = static_cast<double>(end.QuadPart - start.QuadPart) * 1000.0 / static_cast<double>(freq.QuadPart);
        Log_Printf("XRBridge: TIMING %s: %.2f ms", name, ms);
        if (budget && *budget > 0)
            --(*budget);
    }
};

// Always-on stall watch (2026-09-16). The pacing line showed our own path
// spiking to 200 ms and beyond in every five second window while its average
// stayed near one frame - which is judder while turning and nothing while
// still. ScopedTimer only reports when a budget or a periodic gate lets it,
// so a stall between those moments left no trace at all. This one is silent
// until a stage actually takes too long, which is exactly the frame worth
// knowing about.
constexpr double kStallMs = 40.0;

struct StallWatch {
    const char* name;
    double startMs;

    explicit StallWatch(const char* n) : name(n), startMs(NowMillis()) {}

    ~StallWatch()
    {
        const double ms = NowMillis() - startMs;
        if (ms < kStallMs)
            return;
        static ULONGLONG s_lastMs = 0;
        static int s_inWindow = 0;
        const ULONGLONG now = GetTickCount64();
        if (now - s_lastMs > 1000) {
            s_lastMs = now;
            s_inWindow = 0;
        }
        // At most a handful a second: a stall storm must not become a log
        // storm, which would itself cost frames.
        if (++s_inWindow <= 4)
            Log_Printf("XRBridge stall: %s took %.0f ms", name, ms);
    }
};

HWND CreateHiddenWindow()
{
    static bool classRegistered = false;
    static const char* kClassName = "RE5VR_BridgeWindowClass";

    if (!classRegistered) {
        WNDCLASSA wc = {};
        wc.lpfnWndProc = DefWindowProcA;
        wc.hInstance = GetModuleHandleA(nullptr);
        wc.lpszClassName = kClassName;
        RegisterClassA(&wc);
        classRegistered = true;
    }

    return CreateWindowExA(0, kClassName, "RE5VR Bridge", WS_POPUP,
        0, 0, 4, 4, nullptr, nullptr, GetModuleHandleA(nullptr), nullptr);
}

bool CreateBridgeDevice(HWND hwnd)
{
    if (!g_RealDirect3DCreate9Ex) {
        Log_Printf("XRBridge: CreateBridgeDevice: real Direct3DCreate9Ex not resolved yet");
        return false;
    }

    HRESULT hr = g_RealDirect3DCreate9Ex(D3D_SDK_VERSION, &g_bridgeD3D9);
    if (FAILED(hr) || !g_bridgeD3D9) {
        Log_Printf("XRBridge: CreateBridgeDevice: Direct3DCreate9Ex failed (hr=0x%08lX)", hr);
        return false;
    }

    D3DPRESENT_PARAMETERS pp = {};
    pp.Windowed = TRUE;
    pp.SwapEffect = D3DSWAPEFFECT_DISCARD;
    pp.BackBufferWidth = 4;
    pp.BackBufferHeight = 4;
    pp.BackBufferFormat = D3DFMT_UNKNOWN;
    pp.hDeviceWindow = hwnd;

    hr = g_bridgeD3D9->CreateDeviceEx(D3DADAPTER_DEFAULT, D3DDEVTYPE_HAL, hwnd,
        D3DCREATE_HARDWARE_VERTEXPROCESSING | D3DCREATE_MULTITHREADED,
        &pp, nullptr, &g_bridgeDevice);
    if (FAILED(hr) || !g_bridgeDevice) {
        Log_Printf("XRBridge: CreateBridgeDevice: CreateDeviceEx failed (hr=0x%08lX)", hr);
        return false;
    }

    return true;
}

// Deliberately always D3DFMT_A8R8G8B8, regardless of what the game's own
// backbuffer format actually is (e.g. this session it was D3DFMT_X8R8G8B8,
// no alpha) - a real bug found and fixed 2026-07-28: this bridge texture
// was originally created with g_backbufferFormat directly, which meant
// when the D3D9Ex-shared texture got opened as a D3D11 resource, it came
// back as DXGI_FORMAT_B8G8R8X8_UNORM, not the DXGI_FORMAT_B8G8R8A8_UNORM
// the OpenXR swapchain was created with - CopyResource between mismatched
// DXGI formats fails SILENTLY (no error, no exception, the copy just
// doesn't happen), which is exactly what produced a black headset view
// despite every log line reporting success. Confirmed against fear-vr's
// own shipped implementation (src/host64/ipc_bridge.cpp), which explicitly
// REJECTS any shared texture that isn't exactly DXGI_FORMAT_B8G8R8A8_UNORM
// - i.e. they deliberately target a fixed alpha-having format for their
// own bridge texture too, not whatever the game's real backbuffer is.
// Safe: D3DFMT_X8R8G8B8 and D3DFMT_A8R8G8B8 are byte-identical (32bpp
// BGRX vs BGRA - only whether the top byte is read as "unused" or
// "alpha"), and CopyHalfToEye's memcpy step is already a raw byte copy
// that doesn't care about the format label either side carries.
constexpr D3DFORMAT kBridgeFormat = D3DFMT_A8R8G8B8;

bool CreateSharedEyeTexture(IDirect3DTexture9** outTex, IDirect3DSurface9** outSurf, HANDLE* outHandle)
{
    *outHandle = nullptr;
    HRESULT hr = g_bridgeDevice->CreateTexture(g_eyeWidth, g_eyeHeight, 1, D3DUSAGE_RENDERTARGET,
        kBridgeFormat, D3DPOOL_DEFAULT, outTex, outHandle);
    if (FAILED(hr) || !*outTex) {
        Log_Printf("XRBridge: CreateSharedEyeTexture failed (hr=0x%08lX)", hr);
        return false;
    }
    (*outTex)->GetSurfaceLevel(0, outSurf);
    return true;
}

// Unlike the OpenVR version, this only builds the D3D9-side half of the
// bridge (shared textures + sysmem surfaces) - the D3D11 device and the
// OpenSharedResource calls now happen earlier, in
// CreateXrSessionAndSwapchains, since OpenXR needs that same device to
// exist BEFORE xrCreateSession (it's passed in the graphics binding).
// xrCreateSession behind a structured-exception guard. Deliberately tiny and
// free of anything needing unwinding, which is what lets __try live in a C++
// translation unit compiled without /EHa. Catching an access violation and
// carrying on is normally a bad idea - the faulting component's state is
// unknowable afterwards - but the alternative here is the process dying
// outright, and we never touch that session again on this path.
XrResult CreateSessionGuarded(XrInstance instance, const XrSessionCreateInfo* info, XrSession* out, DWORD* outSehCode)
{
    __try {
        return xrCreateSession(instance, info, out);
    } __except (*outSehCode = GetExceptionCode(), EXCEPTION_EXECUTE_HANDLER) {
        return XR_ERROR_RUNTIME_FAILURE;
    }
}

bool EnsureBridgeReady(IDirect3DDevice9* pGameDevice)
{
    if (g_bridgeReady)
        return true;
    if (!g_d3d11Device) {
        Log_Printf("XRBridge: EnsureBridgeReady: no D3D11 device yet (session not built)");
        return false;
    }

    IDirect3DSurface9* backbuffer = nullptr;
    if (FAILED(pGameDevice->GetBackBuffer(0, 0, D3DBACKBUFFER_TYPE_MONO, &backbuffer)) || !backbuffer) {
        Log_Printf("XRBridge: EnsureBridgeReady: GetBackBuffer failed");
        return false;
    }
    D3DSURFACE_DESC desc = {};
    backbuffer->GetDesc(&desc);
    backbuffer->Release();

    g_backbufferFormat = desc.Format;
    g_eyeWidth = desc.Width / 2;
    g_eyeHeight = desc.Height;

    // 2026-09-10: D3D12 addon bridge path - skip the entire D3D9 bridge-
    // device/shared-surface machinery below (it's what CRASHES against
    // dgVoodoo2, see re5vr_project memory) and just create plain D3D11
    // textures directly, in the addon's own real format, for
    // D3D12AddonBridge_CopyToEyeSlots to write into via
    // CopySubresourceRegion. No D3D9 involvement, no shared handles on
    // this side at all - the addon already handled that on its side.
    if (g_usingD3D12AddonPath) {
        if (g_d3d11LeftTex[0] && g_d3d11RightTex[0]) {
            g_bridgeReady = true;
            return true;
        }

        D3D11_TEXTURE2D_DESC texDesc = {};
        texDesc.Width = g_eyeWidth;
        texDesc.Height = g_eyeHeight;
        texDesc.MipLevels = 1;
        texDesc.ArraySize = 1;
        texDesc.Format = g_addonFrameFormat;
        texDesc.SampleDesc.Count = 1;
        texDesc.Usage = D3D11_USAGE_DEFAULT;
        texDesc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;

        for (int slot = 0; slot < 2; ++slot) {
            HRESULT texHr = g_d3d11Device->CreateTexture2D(&texDesc, nullptr, &g_d3d11LeftTex[slot]);
            if (FAILED(texHr)) {
                Log_Printf("XRBridge: EnsureBridgeReady (D3D12 addon path): CreateTexture2D (left, slot=%d) failed (hr=0x%08lX)", slot, texHr);
                return false;
            }
            texHr = g_d3d11Device->CreateTexture2D(&texDesc, nullptr, &g_d3d11RightTex[slot]);
            if (FAILED(texHr)) {
                Log_Printf("XRBridge: EnsureBridgeReady (D3D12 addon path): CreateTexture2D (right, slot=%d) failed (hr=0x%08lX)", slot, texHr);
                return false;
            }
        }

        Log_Printf("XRBridge: EnsureBridgeReady (D3D12 addon path): ready (eye %ux%u, format=%d)",
            g_eyeWidth, g_eyeHeight, static_cast<int>(g_addonFrameFormat));
        g_bridgeReady = true;
        return true;
    }

    g_bridgeWindow = CreateHiddenWindow();
    if (!g_bridgeWindow) {
        Log_Printf("XRBridge: hidden window creation failed");
        return false;
    }

    Log_Printf("XRBridge: EnsureBridgeReady: about to CreateBridgeDevice");
    if (!CreateBridgeDevice(g_bridgeWindow))
        return false;
    Log_Printf("XRBridge: EnsureBridgeReady: CreateBridgeDevice OK");

    for (int slot = 0; slot < 2; ++slot) {
        Log_Printf("XRBridge: EnsureBridgeReady: about to CreateSharedEyeTexture (left, slot=%d)", slot);
        if (!CreateSharedEyeTexture(&g_bridgeLeftTex[slot], &g_bridgeLeftSurf[slot], &g_leftSharedHandle[slot]))
            return false;
        Log_Printf("XRBridge: EnsureBridgeReady: CreateSharedEyeTexture (left, slot=%d) OK, handle=%p", slot, g_leftSharedHandle[slot]);
        Log_Printf("XRBridge: EnsureBridgeReady: about to CreateSharedEyeTexture (right, slot=%d)", slot);
        if (!CreateSharedEyeTexture(&g_bridgeRightTex[slot], &g_bridgeRightSurf[slot], &g_rightSharedHandle[slot]))
            return false;
        Log_Printf("XRBridge: EnsureBridgeReady: CreateSharedEyeTexture (right, slot=%d) OK, handle=%p", slot, g_rightSharedHandle[slot]);
    }

    // kBridgeFormat here too, matching bridgeTarget (g_bridgeLeftSurf/
    // RightSurf) - UpdateSurface requires identical formats on both sides,
    // same reasoning as CreateSharedEyeTexture above.
    Log_Printf("XRBridge: EnsureBridgeReady: about to CreateOffscreenPlainSurface (bridge left sysmem)");
    HRESULT hr = g_bridgeDevice->CreateOffscreenPlainSurface(g_eyeWidth, g_eyeHeight, kBridgeFormat,
        D3DPOOL_SYSTEMMEM, &g_bridgeLeftSysMem, nullptr);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: bridge left sysmem surface failed (hr=0x%08lX)", hr);
        return false;
    }
    Log_Printf("XRBridge: EnsureBridgeReady: about to CreateOffscreenPlainSurface (bridge right sysmem)");
    hr = g_bridgeDevice->CreateOffscreenPlainSurface(g_eyeWidth, g_eyeHeight, kBridgeFormat,
        D3DPOOL_SYSTEMMEM, &g_bridgeRightSysMem, nullptr);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: bridge right sysmem surface failed (hr=0x%08lX)", hr);
        return false;
    }

    Log_Printf("XRBridge: EnsureBridgeReady: about to CreateRenderTarget (game left crop)");
    hr = pGameDevice->CreateRenderTarget(g_eyeWidth, g_eyeHeight, g_backbufferFormat,
        D3DMULTISAMPLE_NONE, 0, FALSE, &g_gameLeftCrop, nullptr);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: game left crop render target failed (hr=0x%08lX)", hr);
        return false;
    }
    Log_Printf("XRBridge: EnsureBridgeReady: about to CreateRenderTarget (game right crop)");
    hr = pGameDevice->CreateRenderTarget(g_eyeWidth, g_eyeHeight, g_backbufferFormat,
        D3DMULTISAMPLE_NONE, 0, FALSE, &g_gameRightCrop, nullptr);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: game right crop render target failed (hr=0x%08lX)", hr);
        return false;
    }

    Log_Printf("XRBridge: EnsureBridgeReady: about to CreateOffscreenPlainSurface (game left sysmem)");
    hr = pGameDevice->CreateOffscreenPlainSurface(g_eyeWidth, g_eyeHeight, g_backbufferFormat,
        D3DPOOL_SYSTEMMEM, &g_gameLeftSysMem, nullptr);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: game left sysmem surface failed (hr=0x%08lX)", hr);
        return false;
    }
    Log_Printf("XRBridge: EnsureBridgeReady: about to CreateOffscreenPlainSurface (game right sysmem)");
    hr = pGameDevice->CreateOffscreenPlainSurface(g_eyeWidth, g_eyeHeight, g_backbufferFormat,
        D3DPOOL_SYSTEMMEM, &g_gameRightSysMem, nullptr);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: game right sysmem surface failed (hr=0x%08lX)", hr);
        return false;
    }

    for (int slot = 0; slot < 2; ++slot) {
        Log_Printf("XRBridge: EnsureBridgeReady: about to OpenSharedResource (left, slot=%d, handle=%p)", slot, g_leftSharedHandle[slot]);
        hr = g_d3d11Device->OpenSharedResource(g_leftSharedHandle[slot], __uuidof(ID3D11Texture2D),
            reinterpret_cast<void**>(&g_d3d11LeftTex[slot]));
        if (FAILED(hr)) {
            Log_Printf("XRBridge: OpenSharedResource (left, slot=%d) failed (hr=0x%08lX)", slot, hr);
            return false;
        }
        Log_Printf("XRBridge: EnsureBridgeReady: OpenSharedResource (left, slot=%d) OK", slot);
        Log_Printf("XRBridge: EnsureBridgeReady: about to OpenSharedResource (right, slot=%d, handle=%p)", slot, g_rightSharedHandle[slot]);
        hr = g_d3d11Device->OpenSharedResource(g_rightSharedHandle[slot], __uuidof(ID3D11Texture2D),
            reinterpret_cast<void**>(&g_d3d11RightTex[slot]));
        if (FAILED(hr)) {
            Log_Printf("XRBridge: OpenSharedResource (right, slot=%d) failed (hr=0x%08lX)", slot, hr);
            return false;
        }
        Log_Printf("XRBridge: EnsureBridgeReady: OpenSharedResource (right, slot=%d) OK", slot);
    }

    // Diagnostic (2026-07-28, see kBridgeFormat's comment for why this
    // matters): confirm the opened D3D11 resource's real DXGI format
    // actually matches what CreateXrSessionAndSwapchains hardcoded for the
    // swapchain (DXGI_FORMAT_B8G8R8A8_UNORM = 87) - a mismatch here means
    // CopyResource will silently no-op every frame with no other symptom
    // than a black headset view, exactly as fear-vr's own bridge code
    // explicitly guards against (src/host64/ipc_bridge.cpp).
    D3D11_TEXTURE2D_DESC openedDesc = {};
    g_d3d11LeftTex[0]->GetDesc(&openedDesc);
    constexpr UINT kExpectedDxgiFormat = 87; // DXGI_FORMAT_B8G8R8A8_UNORM
    if (openedDesc.Format != kExpectedDxgiFormat) {
        Log_Printf("XRBridge: WARNING - opened shared texture format=%u, expected %u (B8G8R8A8_UNORM) - CopyResource into the swapchain will silently fail",
            openedDesc.Format, kExpectedDxgiFormat);
    } else {
        Log_Printf("XRBridge: opened shared texture format confirmed DXGI_FORMAT_B8G8R8A8_UNORM, matches swapchain");
    }

    Log_Printf("XRBridge: bridge ready (eye %ux%u, format=%d)", g_eyeWidth, g_eyeHeight, g_backbufferFormat);
    g_bridgeReady = true;
    return true;
}

bool CopyHalfToEye(IDirect3DDevice9* pGameDevice, IDirect3DSurface9* gameBackbuffer, const RECT& srcRect,
    IDirect3DSurface9* gameCrop, IDirect3DSurface9* gameSysMem, IDirect3DSurface9* bridgeSysMem, IDirect3DSurface9* bridgeTarget,
    const char* eyeName)
{
    char label[64];

    // Periodic (non-exhausting) logging - see ScopedTimer's bool
    // constructor and g_copyTimingLogsRemaining's old budget-based
    // approach, which quietly stopped producing data once its fixed
    // budget ran out.
    static UINT64 s_copyCallCount = 0;
    ++s_copyCallCount;
    const bool logThisCall = (s_copyCallCount % 30 == 0);

    HRESULT hr;
    {
        _snprintf_s(label, sizeof(label), _TRUNCATE, "StretchRect(%s)", eyeName);
        ScopedTimer t(label, logThisCall);
        hr = pGameDevice->StretchRect(gameBackbuffer, &srcRect, gameCrop, nullptr, D3DTEXF_NONE);
    }
    if (FAILED(hr)) {
        Log_Printf("XRBridge: CopyHalfToEye: crop StretchRect failed (hr=0x%08lX)", hr);
        return false;
    }

    {
        _snprintf_s(label, sizeof(label), _TRUNCATE, "GetRenderTargetData(%s)", eyeName);
        ScopedTimer t(label, logThisCall);
        hr = pGameDevice->GetRenderTargetData(gameCrop, gameSysMem);
    }
    if (FAILED(hr)) {
        Log_Printf("XRBridge: CopyHalfToEye: GetRenderTargetData failed (hr=0x%08lX)", hr);
        return false;
    }

    D3DLOCKED_RECT srcLocked = {};
    {
        _snprintf_s(label, sizeof(label), _TRUNCATE, "LockRect-src(%s)", eyeName);
        ScopedTimer t(label, logThisCall);
        hr = gameSysMem->LockRect(&srcLocked, nullptr, D3DLOCK_READONLY);
    }
    if (FAILED(hr)) {
        Log_Printf("XRBridge: CopyHalfToEye: LockRect(src) failed (hr=0x%08lX)", hr);
        return false;
    }

    D3DLOCKED_RECT dstLocked = {};
    hr = bridgeSysMem->LockRect(&dstLocked, nullptr, 0);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: CopyHalfToEye: LockRect(dst) failed (hr=0x%08lX)", hr);
        gameSysMem->UnlockRect();
        return false;
    }

    {
        _snprintf_s(label, sizeof(label), _TRUNCATE, "memcpy(%s)", eyeName);
        ScopedTimer t(label, logThisCall);
        const BYTE* srcBytes = static_cast<const BYTE*>(srcLocked.pBits);
        BYTE* dstBytes = static_cast<BYTE*>(dstLocked.pBits);
        const UINT rowBytes = g_eyeWidth * 4; // A8R8G8B8/X8R8G8B8 = 4 bytes/pixel
        for (UINT y = 0; y < g_eyeHeight; ++y)
            std::memcpy(dstBytes + static_cast<size_t>(y) * dstLocked.Pitch,
                srcBytes + static_cast<size_t>(y) * srcLocked.Pitch, rowBytes);
    }

    gameSysMem->UnlockRect();
    bridgeSysMem->UnlockRect();

    {
        _snprintf_s(label, sizeof(label), _TRUNCATE, "UpdateSurface(%s)", eyeName);
        ScopedTimer t(label, logThisCall);
        hr = g_bridgeDevice->UpdateSurface(bridgeSysMem, nullptr, bridgeTarget, nullptr);
    }
    if (FAILED(hr)) {
        Log_Printf("XRBridge: CopyHalfToEye: UpdateSurface failed (hr=0x%08lX)", hr);
        return false;
    }

    return true;
}

// ---- OpenXR-specific: instance/system/session/swapchains ----------------

// Which runtime are we about to talk to? Normally you'd ask the instance
// after creating it, but the extension list has to be decided BEFORE that,
// and on Meta's runtime the extensions we ask for are the suspect - see
// InitOpenXRInstanceAndSystem. The active runtime is a manifest path in the
// registry; this process is 32-bit, so HKLM\SOFTWARE is redirected to
// WOW6432Node for us and we get the 32-bit runtime's manifest, which is the
// one that will actually be loaded.
bool ActiveRuntimeLooksLikeOculus()
{
    HKEY key = nullptr;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "SOFTWARE\\Khronos\\OpenXR\\1", 0, KEY_QUERY_VALUE, &key) != ERROR_SUCCESS)
        return false;

    char path[MAX_PATH * 2] = {};
    DWORD size = sizeof(path) - 1;
    DWORD type = 0;
    const LSTATUS st = RegQueryValueExA(key, "ActiveRuntime", nullptr, &type, reinterpret_cast<BYTE*>(path), &size);
    RegCloseKey(key);
    if (st != ERROR_SUCCESS || (type != REG_SZ && type != REG_EXPAND_SZ))
        return false;

    for (char* p = path; *p; ++p)
        *p = static_cast<char>(tolower(static_cast<unsigned char>(*p)));
    const bool oculus = std::strstr(path, "oculus") != nullptr || std::strstr(path, "meta horizon") != nullptr;
    Log_Printf("XRBridge: active OpenXR runtime manifest is \"%s\"%s", path, oculus ? " (Meta)" : "");
    return oculus;
}

#ifndef XR_VALVE_FRAME_CONTROLLER_INTERACTION_EXTENSION_NAME
#define XR_VALVE_FRAME_CONTROLLER_INTERACTION_EXTENSION_NAME "XR_VALVE_frame_controller_interaction"
#endif

bool InitOpenXRInstanceAndSystem()
{
    // Check whether this runtime supports XR_FB_display_refresh_rate before
    // asking for it - xrCreateInstance fails outright if we request an
    // unsupported extension.
    uint32_t extPropCount = 0;
    xrEnumerateInstanceExtensionProperties(nullptr, 0, &extPropCount, nullptr);
    std::vector<XrExtensionProperties> extProps(extPropCount, { XR_TYPE_EXTENSION_PROPERTIES });
    xrEnumerateInstanceExtensionProperties(nullptr, extPropCount, &extPropCount, extProps.data());
    bool haveDisplayRefreshRateExt = false;
    bool havePerfSettingsExt = false;
    bool haveBodyTrackingExt = false;
    bool haveViveTrackerExt = false;
    bool haveFrameControllerExt = false;
    for (const auto& ext : extProps) {
        if (std::strcmp(ext.extensionName, XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME) == 0) {
            haveDisplayRefreshRateExt = true;
        } else if (std::strcmp(ext.extensionName, XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME) == 0) {
            havePerfSettingsExt = true;
        } else if (std::strcmp(ext.extensionName, XR_FB_BODY_TRACKING_EXTENSION_NAME) == 0) {
            haveBodyTrackingExt = true;
        } else if (std::strcmp(ext.extensionName, XR_HTCX_VIVE_TRACKER_INTERACTION_EXTENSION_NAME) == 0) {
            haveViveTrackerExt = true;
        } else if (std::strcmp(ext.extensionName, XR_VALVE_FRAME_CONTROLLER_INTERACTION_EXTENSION_NAME) == 0) {
            haveFrameControllerExt = true;
        }
    }
    Log_Printf("XRBridge: %s supported by runtime",
        haveDisplayRefreshRateExt ? XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME
                                   : (XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME " NOT"));
    Log_Printf("XRBridge: %s supported by runtime",
        havePerfSettingsExt ? XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME
                             : (XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME " NOT"));

    // Logged because knowing which runtime is loaded explains most VR
    // reports at a glance. It used to gate an experiment: on Meta's runtime,
    // xrCreateSession dies with a null write inside their service IPC client
    // (RuntimeIPCServiceClient_32.dll+0x28561), and since
    // XR_FB_display_refresh_rate is a Meta extension carried over that same
    // IPC, requesting nothing optional seemed worth a try. Tested
    // 2026-09-12: identical crash, same address, same stack. The fault is in
    // their baseline session path, so the extensions are back on - there is
    // nothing to gain by shipping Meta users a degraded instance.
    ActiveRuntimeLooksLikeOculus();

    std::vector<const char*> extensions = { XR_KHR_D3D11_ENABLE_EXTENSION_NAME };
    if (haveDisplayRefreshRateExt)
        extensions.push_back(XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME);
    if (havePerfSettingsExt)
        extensions.push_back(XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME);
    if (haveBodyTrackingExt) {
        Log_Printf("XRBridge: %s supported by runtime", XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME ? XR_FB_BODY_TRACKING_EXTENSION_NAME : XR_FB_BODY_TRACKING_EXTENSION_NAME);
        extensions.push_back(XR_FB_BODY_TRACKING_EXTENSION_NAME);
    } else {
        Log_Printf("XRBridge: %s NOT supported by runtime (using Vive Trackers / Quest 3 inside-out estimator)", XR_FB_BODY_TRACKING_EXTENSION_NAME);
    }
    if (haveViveTrackerExt) {
        Log_Printf("XRBridge: %s supported by runtime (Vive Trackers enabled for SteamLink / SteamVR / Virtual Desktop)",
            XR_HTCX_VIVE_TRACKER_INTERACTION_EXTENSION_NAME);
        extensions.push_back(XR_HTCX_VIVE_TRACKER_INTERACTION_EXTENSION_NAME);
    } else {
        Log_Printf("XRBridge: %s NOT supported by runtime", XR_HTCX_VIVE_TRACKER_INTERACTION_EXTENSION_NAME);
    }
    if (haveFrameControllerExt) {
        Log_Printf("XRBridge: %s supported by runtime (Steam Frame controllers enabled)",
            XR_VALVE_FRAME_CONTROLLER_INTERACTION_EXTENSION_NAME);
        extensions.push_back(XR_VALVE_FRAME_CONTROLLER_INTERACTION_EXTENSION_NAME);
    } else {
        Log_Printf("XRBridge: %s NOT supported by runtime", XR_VALVE_FRAME_CONTROLLER_INTERACTION_EXTENSION_NAME);
    }

    XrInstanceCreateInfo instanceInfo{ XR_TYPE_INSTANCE_CREATE_INFO };
    instanceInfo.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
    instanceInfo.enabledExtensionNames = extensions.data();
    strncpy_s(instanceInfo.applicationInfo.applicationName, "RE5VR", XR_MAX_APPLICATION_NAME_SIZE - 1);
    instanceInfo.applicationInfo.applicationVersion = 1;
    instanceInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    XrResult r = xrCreateInstance(&instanceInfo, &g_xrInstance);
    if (XR_FAILED(r)) {
        // By name, and with what it usually means (2026-09-21). This printed a
        // bare -13, and the line after it guessed "no headset or no OpenXR
        // runtime?" - which was wrong for the tester it happened to: they had
        // both. The runtime DLL had loaded, since the extension list above came
        // back fine; it was the runtime failing to reach its own server.
        Log_Printf("XRBridge: xrCreateInstance failed -> %s (%d)", XrResultName(r), static_cast<int>(r));
        if (r == XR_ERROR_INSTANCE_LOST || r == XR_ERROR_RUNTIME_FAILURE) {
            Log_Printf("XRBridge: SteamVR processes at this moment - vrserver %s, vrmonitor %s, vrcompositor %s",
                ProcessIsRunning("vrserver.exe") ? "RUNNING" : "not running",
                ProcessIsRunning("vrmonitor.exe") ? "RUNNING" : "not running",
                ProcessIsRunning("vrcompositor.exe") ? "RUNNING" : "not running");
            Log_Printf("XRBridge: the runtime loaded but could not reach its own server. With SteamVR this "
                       "is what you get while it is still starting up - and it can take twenty seconds. "
                       "We keep asking, so leave it alone and it will come on by itself.");
        } else if (r == XR_ERROR_EXTENSION_NOT_PRESENT) {
            Log_Printf("XRBridge: the runtime does not offer Direct3D 11 to 32-bit programs, which RE5 is "
                       "and needs. Try a different OpenXR runtime.");
        }
        g_xrInstance = XR_NULL_HANDLE;
        return false;
    }

    if (haveDisplayRefreshRateExt) {
        xrGetInstanceProcAddr(g_xrInstance, "xrEnumerateDisplayRefreshRatesFB",
            reinterpret_cast<PFN_xrVoidFunction*>(&g_xrEnumerateDisplayRefreshRatesFB));
        xrGetInstanceProcAddr(g_xrInstance, "xrGetDisplayRefreshRateFB",
            reinterpret_cast<PFN_xrVoidFunction*>(&g_xrGetDisplayRefreshRateFB));
        xrGetInstanceProcAddr(g_xrInstance, "xrRequestDisplayRefreshRateFB",
            reinterpret_cast<PFN_xrVoidFunction*>(&g_xrRequestDisplayRefreshRateFB));
        g_displayRefreshRateExtSupported = g_xrEnumerateDisplayRefreshRatesFB && g_xrRequestDisplayRefreshRateFB;
        Log_Printf("XRBridge: display refresh rate function pointers resolved -> %s",
            g_displayRefreshRateExtSupported ? "OK" : "FAILED");
    }

    if (havePerfSettingsExt) {
        xrGetInstanceProcAddr(g_xrInstance, "xrPerfSettingsSetPerformanceLevelEXT",
            reinterpret_cast<PFN_xrVoidFunction*>(&g_xrPerfSettingsSetPerformanceLevelEXT));
        g_perfSettingsExtSupported = g_xrPerfSettingsSetPerformanceLevelEXT != nullptr;
        Log_Printf("XRBridge: perf settings function pointer resolved -> %s",
            g_perfSettingsExtSupported ? "OK" : "FAILED");
    }
    if (haveBodyTrackingExt) {
        xrGetInstanceProcAddr(g_xrInstance, "xrCreateBodyTrackerFB",
            reinterpret_cast<PFN_xrVoidFunction*>(&g_xrCreateBodyTrackerFB));
        xrGetInstanceProcAddr(g_xrInstance, "xrDestroyBodyTrackerFB",
            reinterpret_cast<PFN_xrVoidFunction*>(&g_xrDestroyBodyTrackerFB));
        xrGetInstanceProcAddr(g_xrInstance, "xrLocateBodyJointsFB",
            reinterpret_cast<PFN_xrVoidFunction*>(&g_xrLocateBodyJointsFB));
        g_bodyTrackingExtSupported = g_xrCreateBodyTrackerFB && g_xrDestroyBodyTrackerFB && g_xrLocateBodyJointsFB;
        Log_Printf("XRBridge: XR_FB_body_tracking function pointers resolved -> %s",
            g_bodyTrackingExtSupported ? "OK" : "FAILED");
    }
    if (false) {
        Log_Printf("XRBridge: perf settings function pointer resolved -> %s",
            g_perfSettingsExtSupported ? "OK" : "FAILED");
    }

    XrInstanceProperties instanceProps{ XR_TYPE_INSTANCE_PROPERTIES };
    if (XR_SUCCEEDED(xrGetInstanceProperties(g_xrInstance, &instanceProps))) {
        Log_Printf("XRBridge: xrCreateInstance OK - runtime \"%s\" version 0x%llX",
            instanceProps.runtimeName, static_cast<unsigned long long>(instanceProps.runtimeVersion));
        strncpy_s(g_statusRuntimeName, instanceProps.runtimeName, _TRUNCATE);

        // 2026-09-12: a tester on Meta Link (Quest 3, "Oculus" runtime) lost
        // the whole process inside xrCreateSession - no exception for the
        // crash reporter to catch, so the runtime killed it outright. The
        // same machine, same build, works when SteamVR is made the active
        // OpenXR runtime. Everything up to here succeeds, so the log looks
        // healthy right until the game vanishes; say so plainly instead.
        if (std::strstr(instanceProps.runtimeName, "Oculus") != nullptr) {
            Log_Printf("XRBridge: WARNING - this is Meta's own OpenXR runtime. It has been seen to kill this "
                       "(32-bit) game during xrCreateSession. If the game disappears now, set SteamVR as the "
                       "active OpenXR runtime and try again - same headset, same Link connection, it just "
                       "routes through a runtime that works.");
        }
    }

    XrSystemGetInfo systemInfo{ XR_TYPE_SYSTEM_GET_INFO };
    systemInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    r = xrGetSystem(g_xrInstance, &systemInfo, &g_xrSystemId);
    if (XR_FAILED(r)) {
        Log_Printf("XRBridge: xrGetSystem failed -> %s", XrResultName(r));
        xrDestroyInstance(g_xrInstance);
        g_xrInstance = XR_NULL_HANDLE;
        return false;
    }

    XrSystemBodyTrackingPropertiesFB bodyTrackingProps{ XR_TYPE_SYSTEM_BODY_TRACKING_PROPERTIES_FB };
    XrSystemProperties systemProps{ XR_TYPE_SYSTEM_PROPERTIES };
    if (g_bodyTrackingExtSupported)
        systemProps.next = &bodyTrackingProps;
    if (XR_SUCCEEDED(xrGetSystemProperties(g_xrInstance, g_xrSystemId, &systemProps))) {
        g_systemSupportsBodyTracking = g_bodyTrackingExtSupported && (bodyTrackingProps.supportsBodyTracking == XR_TRUE);
        Log_Printf("XRBridge: xrGetSystem OK - system \"%s\" (vendorId=%u, bodyTracking=%s)",
            systemProps.systemName, systemProps.vendorId,
            g_systemSupportsBodyTracking ? "YES (XR_FB_body_tracking)" : "inside-out estimator");
        strncpy_s(g_statusSystemName, systemProps.systemName, _TRUNCATE);
    }

    uint32_t viewCount = 0;
    xrEnumerateViewConfigurationViews(g_xrInstance, g_xrSystemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
        0, &viewCount, nullptr);
    std::vector<XrViewConfigurationView> viewConfigs(viewCount, { XR_TYPE_VIEW_CONFIGURATION_VIEW });
    r = xrEnumerateViewConfigurationViews(g_xrInstance, g_xrSystemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
        viewCount, &viewCount, viewConfigs.data());
    if (XR_SUCCEEDED(r) && viewCount > 0) {
        g_recommendedEyeWidth = viewConfigs[0].recommendedImageRectWidth;
        g_recommendedEyeHeight = viewConfigs[0].recommendedImageRectHeight;
        Log_Printf("XRBridge: runtime recommends %ux%u per eye (max %ux%u)",
            g_recommendedEyeWidth, g_recommendedEyeHeight,
            viewConfigs[0].maxImageRectWidth, viewConfigs[0].maxImageRectHeight);
    } else {
        Log_Printf("XRBridge: xrEnumerateViewConfigurationViews failed -> %s", XrResultName(r));
    }

    // Motion controllers & optional Vive Trackers / Steam Frame controllers: actions must exist before any session does.
    XrInput_OnInstanceCreated(g_xrInstance, haveViveTrackerExt, haveFrameControllerExt);

    return true;
}

// Creates the ONE D3D11 device this whole bridge uses (see its
// declaration), on the exact adapter OpenXR requires, then xrCreateSession
// with it as the graphics binding, a LOCAL reference space, and one
// swapchain per eye at our own chosen resolution (half the game's
// backbuffer, matching CopyResource's "identical dimensions" requirement
// against the bridge's D3D9Ex-origin eye textures - not the runtime's
// merely-recommended size).
bool CreateEyeSwapchains(UINT eyeWidth, UINT eyeHeight);

bool CreateD3D11DeviceFor(const XrGraphicsRequirementsD3D11KHR& gfxReq)
{
    IDXGIFactory1* dxgiFactory = nullptr;
    if (FAILED(CreateDXGIFactory1(__uuidof(IDXGIFactory1), reinterpret_cast<void**>(&dxgiFactory)))) {
        Log_Printf("XRBridge: CreateDXGIFactory1 failed");
        return false;
    }
    IDXGIAdapter1* chosenAdapter = nullptr;

    // 2026-09-10: prefer IDXGIFactory4::EnumAdapterByLuid over a manual
    // EnumAdapters1 loop - a real prior-art report (ValveSoftware/openvr
    // #539, an unrelated project hitting this exact same
    // OpenSharedResource E_INVALIDARG symptom on a dual-GPU laptop) found
    // that even switching from the legacy IDXGIFactory::EnumAdapters to
    // IDXGIFactory1::EnumAdapters1 changed the outcome for otherwise-
    // identical adapter selection - suggesting the exact DXGI call used
    // to resolve an adapter can matter for cross-API shared-resource
    // behavior beyond just "same LUID" (which this project already
    // confirmed matches - see re5vr_project memory). EnumAdapterByLuid
    // asks DXGI directly for the adapter with this specific LUID, rather
    // than us re-deriving it via a loop-and-compare - the most direct/
    // canonical resolution available, worth trying given that precedent.
    IDXGIFactory4* dxgiFactory4 = nullptr;
    if (SUCCEEDED(dxgiFactory->QueryInterface(__uuidof(IDXGIFactory4), reinterpret_cast<void**>(&dxgiFactory4)))) {
        HRESULT luidHr = dxgiFactory4->EnumAdapterByLuid(gfxReq.adapterLuid, __uuidof(IDXGIAdapter1), reinterpret_cast<void**>(&chosenAdapter));
        Log_Printf("XRBridge: IDXGIFactory4::EnumAdapterByLuid -> %s (hr=0x%08lX)", SUCCEEDED(luidHr) ? "OK" : "FAILED", luidHr);
        dxgiFactory4->Release();
    } else {
        Log_Printf("XRBridge: QueryInterface(IDXGIFactory4) failed - falling back to manual EnumAdapters1 loop");
    }

    if (!chosenAdapter) {
        for (UINT i = 0; ; ++i) {
            IDXGIAdapter1* adapter = nullptr;
            if (dxgiFactory->EnumAdapters1(i, &adapter) == DXGI_ERROR_NOT_FOUND)
                break;
            DXGI_ADAPTER_DESC1 desc;
            adapter->GetDesc1(&desc);
            if (desc.AdapterLuid.LowPart == gfxReq.adapterLuid.LowPart && desc.AdapterLuid.HighPart == gfxReq.adapterLuid.HighPart) {
                chosenAdapter = adapter;
                break;
            }
            adapter->Release();
        }
    }
    dxgiFactory->Release();
    if (!chosenAdapter) {
        Log_Printf("XRBridge: could not find the DXGI adapter matching OpenXR's required LUID (%08lX:%08lX)",
            gfxReq.adapterLuid.HighPart, gfxReq.adapterLuid.LowPart);
        return false;
    }

    // 2026-09-10: try the D3D11 debug/validation layer first - every
    // plausible cause for the D3D12 addon bridge's OpenSharedResource1
    // E_INVALIDARG has been ruled out with direct evidence (stale
    // handle, format, adapter mismatch, resource state,
    // SharedResourceCompatibilityTier - see re5vr_project memory), so a
    // bare HRESULT isn't enough anymore. The debug layer emits specific,
    // human-readable validation messages via OutputDebugString
    // (catchable with DebugView, same tool already used earlier this
    // session) that should explain exactly what it doesn't like about
    // the shared-resource open, instead of continuing to guess. Falls
    // back to the plain device if the debug layer isn't installed
    // (DXGI_ERROR_SDK_COMPONENT_MISSING) - this machine has Visual
    // Studio installed so it likely is, but don't hard-fail the whole
    // bridge if not.
    D3D_FEATURE_LEVEL achievedLevel;
    HRESULT hr = E_FAIL;
#if defined(_DEBUG)
    hr = D3D11CreateDevice(chosenAdapter, D3D_DRIVER_TYPE_UNKNOWN, nullptr, D3D11_CREATE_DEVICE_DEBUG, nullptr, 0,
        D3D11_SDK_VERSION, &g_d3d11Device, &achievedLevel, &g_d3d11Context);
    if (FAILED(hr)) {
        Log_Printf("XRBridge: D3D11CreateDevice with D3D11_CREATE_DEVICE_DEBUG failed (hr=0x%08lX) - debug layer probably not installed, falling back to non-debug device", hr);
        hr = D3D11CreateDevice(chosenAdapter, D3D_DRIVER_TYPE_UNKNOWN, nullptr, 0, nullptr, 0,
            D3D11_SDK_VERSION, &g_d3d11Device, &achievedLevel, &g_d3d11Context);
    }
#else
    hr = D3D11CreateDevice(chosenAdapter, D3D_DRIVER_TYPE_UNKNOWN, nullptr, 0, nullptr, 0,
        D3D11_SDK_VERSION, &g_d3d11Device, &achievedLevel, &g_d3d11Context);
#endif
    chosenAdapter->Release();
    if (FAILED(hr)) {
        Log_Printf("XRBridge: D3D11CreateDevice (on OpenXR's required adapter) failed (hr=0x%08lX)", hr);
        return false;
    }
    Log_Printf("XRBridge: D3D11 device created, achieved feature level = 0x%04X", static_cast<unsigned>(achievedLevel));

    // An ID3D11DeviceContext is NOT thread-safe, and as of the D3D12
    // addon path there are genuinely two threads using this one:
    // XrSubmitOneFrame (submit thread) copies eye textures into the
    // OpenXR swapchain images, while VRBridge_OnEndScene (the GAME's
    // main thread) copies the addon's shared frame into those same eye
    // textures via D3D12AddonBridge_CopyToEyeSlots.
    //
    // This is almost certainly the freeze that has survived every
    // producer-side fix so far: it appeared the moment the addon path
    // started actually delivering frames, which is precisely when the
    // main thread began touching this context at all. Before that,
    // CopyToEyeSlots never ran and the submit thread had the context to
    // itself - which is why the old D3D9 path never hit this.
    //
    // SetMultithreadProtected makes the runtime take its own lock around
    // context access, which is exactly what this situation is for.
    ID3D11Multithread* multithread = nullptr;
    if (SUCCEEDED(g_d3d11Context->QueryInterface(__uuidof(ID3D11Multithread), reinterpret_cast<void**>(&multithread)))) {
        const BOOL wasProtected = multithread->SetMultithreadProtected(TRUE);
        Log_Printf("XRBridge: ID3D11Multithread::SetMultithreadProtected(TRUE) -> OK (was %s)",
            wasProtected ? "already protected" : "unprotected");
        multithread->Release();
    } else {
        Log_Printf("XRBridge: WARNING - QueryInterface(ID3D11Multithread) failed; the submit thread and the game's main thread will share an unprotected D3D11 context");
    }
    return true;
}

bool CreateXrSessionAndSwapchains(UINT eyeWidth, UINT eyeHeight, D3DFORMAT d3d9Format)
{
    auto xrGetD3D11GraphicsRequirementsKHR = reinterpret_cast<PFN_xrGetD3D11GraphicsRequirementsKHR>(
        [] {
            PFN_xrVoidFunction fn = nullptr;
            xrGetInstanceProcAddr(g_xrInstance, "xrGetD3D11GraphicsRequirementsKHR", &fn);
            return fn;
        }());
    if (!xrGetD3D11GraphicsRequirementsKHR) {
        Log_Printf("XRBridge: xrGetInstanceProcAddr(xrGetD3D11GraphicsRequirementsKHR) failed");
        return false;
    }

    XrGraphicsRequirementsD3D11KHR gfxReq{ XR_TYPE_GRAPHICS_REQUIREMENTS_D3D11_KHR };
    XrResult r = xrGetD3D11GraphicsRequirementsKHR(g_xrInstance, g_xrSystemId, &gfxReq);
    if (XR_FAILED(r)) {
        Log_Printf("XRBridge: xrGetD3D11GraphicsRequirementsKHR failed -> %s", XrResultName(r));
        return false;
    }

    // One D3D11 device for the whole run: sessions come and go with VR on
    // and off (2026-09-14), the device the runtime binds to stays.
    if (!g_d3d11Device && !CreateD3D11DeviceFor(gfxReq))
        return false;

    // 2026-09-12: the addon bridge init USED to run here, before
    // xrCreateSession, because the swapchain format below needs to match
    // the addon's real source format. It only has to happen before that
    // choice, though - not before the session - and doing it first meant we
    // handed the runtime a D3D11 device that already had two foreign D3D12
    // shared textures opened on it, which no ordinary OpenXR app does. A
    // tester's process was killed outright inside xrCreateSession on Meta's
    // runtime, so it now runs AFTER the session exists, leaving the device
    // in the state a runtime expects at binding time. Nothing else about it
    // changes; see the format-selection block below, which is still the
    // first thing that reads g_usingD3D12AddonPath.
    XrGraphicsBindingD3D11KHR binding{ XR_TYPE_GRAPHICS_BINDING_D3D11_KHR };
    binding.device = g_d3d11Device;

    XrSessionCreateInfo sessionInfo{ XR_TYPE_SESSION_CREATE_INFO };
    sessionInfo.next = &binding;
    sessionInfo.systemId = g_xrSystemId;
    // Guarded because Meta's own runtime faults in here. Confirmed
    // 2026-09-12 from Windows Error Reporting on two machines: an access
    // violation at RuntimeIPCServiceClient_32.dll+0x28561 (Meta Horizon
    // 208.0.47.535), inside their 32-bit runtime's service IPC client, which
    // took the whole game down with it. Nothing on our side can prevent
    // their bug - but losing the player's session to it is avoidable, so
    // catch it, leave XR off, and let them keep playing flat.
    Log_Printf("XRBridge: calling xrCreateSession (D3D11 device=%p)", g_d3d11Device);
    DWORD sehCode = 0;
    r = CreateSessionGuarded(g_xrInstance, &sessionInfo, &g_xrSession, &sehCode);
    if (sehCode != 0) {
        Log_Printf("XRBridge: xrCreateSession CRASHED inside the runtime (SEH code 0x%08lX) - VR not started, "
                   "the game keeps running. This is a bug in the OpenXR runtime itself; on Meta's runtime the "
                   "known fault is RuntimeIPCServiceClient_32.dll. Switching the active OpenXR runtime to "
                   "SteamVR avoids it.",
            sehCode);
        return false;
    }
    Log_Printf("XRBridge: xrCreateSession returned %s", XrResultName(r));
    if (XR_FAILED(r)) {
        Log_Printf("XRBridge: xrCreateSession failed -> %s", XrResultName(r));
        return false;
    }

    // Motion controllers: the action set has to be attached before the first
    // sync, and attaching is final (v0.4.3).
    XrInput_AttachToSession(g_xrSession);

    // Enumerate supported reference spaces and prioritize XR_REFERENCE_SPACE_TYPE_STAGE
    // for true physical roomscale locking. STAGE locks the tracking origin and Guardian
    // boundary to the physical room floor so walking across large spaces (e.g. 18ft garage)
    // never causes the Guardian boundary to slide or drift with the player!
    uint32_t refSpaceCount = 0;
    xrEnumerateReferenceSpaces(g_xrSession, 0, &refSpaceCount, nullptr);
    bool stageSupported = false;
    if (refSpaceCount > 0) {
        std::vector<XrReferenceSpaceType> refSpaces(refSpaceCount);
        if (XR_SUCCEEDED(xrEnumerateReferenceSpaces(g_xrSession, refSpaceCount, &refSpaceCount, refSpaces.data()))) {
            for (auto type : refSpaces) {
                if (type == XR_REFERENCE_SPACE_TYPE_STAGE) {
                    stageSupported = true;
                    break;
                }
            }
        }
    }

    XrReferenceSpaceCreateInfo spaceInfo{ XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
    spaceInfo.referenceSpaceType = stageSupported ? XR_REFERENCE_SPACE_TYPE_STAGE : XR_REFERENCE_SPACE_TYPE_LOCAL;
    spaceInfo.poseInReferenceSpace.orientation = { 0, 0, 0, 1 };
    spaceInfo.poseInReferenceSpace.position = { 0, 0, 0 };
    r = xrCreateReferenceSpace(g_xrSession, &spaceInfo, &g_xrLocalSpace);
    if (XR_FAILED(r)) {
        Log_Printf("XRBridge: xrCreateReferenceSpace (%s) failed -> %s, attempting LOCAL fallback",
                   stageSupported ? "STAGE" : "LOCAL", XrResultName(r));
        if (stageSupported) {
            spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
            r = xrCreateReferenceSpace(g_xrSession, &spaceInfo, &g_xrLocalSpace);
        }
        if (XR_FAILED(r)) {
            Log_Printf("XRBridge: xrCreateReferenceSpace failed -> %s", XrResultName(r));
            return false;
        }
    }
    Log_Printf("XRBridge: successfully created reference space: %s",
               spaceInfo.referenceSpaceType == XR_REFERENCE_SPACE_TYPE_STAGE
                   ? "XR_REFERENCE_SPACE_TYPE_STAGE (true physical roomscale, Guardian locked)"
                   : "XR_REFERENCE_SPACE_TYPE_LOCAL (fallback)");

    if (g_bodyTrackingExtSupported && g_systemSupportsBodyTracking && g_xrCreateBodyTrackerFB) {
        XrBodyTrackerCreateInfoFB btCreateInfo{ XR_TYPE_BODY_TRACKER_CREATE_INFO_FB };
        btCreateInfo.bodyJointSet = XR_BODY_JOINT_SET_DEFAULT_FB;
        XrResult btRes = g_xrCreateBodyTrackerFB(g_xrSession, &btCreateInfo, &g_xrBodyTracker);
        Log_Printf("XRBridge: xrCreateBodyTrackerFB -> %s", XR_SUCCEEDED(btRes) ? "OK" : XrResultName(btRes));
        if (XR_FAILED(btRes))
            g_xrBodyTracker = XR_NULL_HANDLE;
    }

    // Now that the runtime has the device, open the dgVoodoo2 addon's shared
    // D3D12 frame on it - see the note above xrCreateSession. Must still
    // happen before the swapchain format is chosen, since that format has to
    // match the addon's real source format family rather than the D3D9
    // backbuffer's.
    D3D12AddonBridgeInfo addonInfo;
    g_usingD3D12AddonPath = D3D12AddonBridge_TryInit(g_d3d11Device, &addonInfo);
    if (g_usingD3D12AddonPath)
        g_addonFrameFormat = addonInfo.format;

    // Pick a swapchain format matching our D3D9 backbuffer's byte layout
    // (D3DFMT_A8R8G8B8 is BGRA) AND its gamma encoding. Prefer the sRGB
    // variant (DXGI_FORMAT_B8G8R8A8_UNORM_SRGB = 91), not plain UNORM (87)
    // - a real bug found 2026-07-28: the first working build (plain UNORM)
    // delivered real pixels (format-mismatch/black-screen bug already
    // fixed) but looked washed-out/wrong-color in the headset, desktop
    // fine. Real game rendering is always sRGB-gamma-encoded; a compositor
    // fed a plain UNORM swapchain either skips or wrongly re-applies gamma
    // correction, producing exactly that washed-out look. Confirmed via
    // fear-vr's own working M1 log (docs/M1-OPENXR-HOST.md /
    // ENVIRONMENT.md): their swapchain format is
    // "DXGI_FORMAT_R8G8B8A8_UNORM_SRGB" - they deliberately chose the sRGB
    // variant too. Safe to still CopyResource from our UNORM-formatted
    // bridge texture (kBridgeFormat) into an SRGB-formatted swapchain
    // image - D3D11 explicitly allows CopyResource between a format and
    // its _SRGB counterpart (same underlying TYPELESS format, only the
    // sampling/blending interpretation differs, which doesn't apply to a
    // raw resource-to-resource copy) - only the *interpretation* changes,
    // not the bytes, which is exactly the fix. Falls back to plain UNORM,
    // then whatever the runtime lists first, if the SRGB variant isn't
    // offered.
    uint32_t formatCount = 0;
    xrEnumerateSwapchainFormats(g_xrSession, 0, &formatCount, nullptr);
    std::vector<int64_t> formats(formatCount);
    xrEnumerateSwapchainFormats(g_xrSession, formatCount, &formatCount, formats.data());
    int64_t chosenFormat = formats.empty() ? 0 : formats[0];

    // 2026-09-10: when the D3D12 addon bridge is active, its real source
    // format (queried from the actual ID3D12Resource, not assumed) may be
    // a different DXGI family than the D3D9 path's BGRA - most likely
    // R8G8B8A8 (28) rather than B8G8R8A8 (87), since that's what
    // dgVoodoo2's own D3D12 backend used in the first working test. Only
    // these two families are handled explicitly (the ones actually
    // observed/plausible here) - anything else falls through to using
    // the addon's exact reported format with no _SRGB upgrade, logged so
    // it's visible rather than silently guessed at.
    constexpr int64_t kDxgiFormatB8G8R8A8Unorm = 87;
    constexpr int64_t kDxgiFormatB8G8R8A8UnormSrgb = 91;
    constexpr int64_t kDxgiFormatR8G8B8A8Unorm = 28;
    constexpr int64_t kDxgiFormatR8G8B8A8UnormSrgb = 29;

    int64_t preferredUnorm = kDxgiFormatB8G8R8A8Unorm;
    int64_t preferredSrgb = kDxgiFormatB8G8R8A8UnormSrgb;
    if (g_usingD3D12AddonPath) {
        const int64_t addonFormat = static_cast<int64_t>(g_addonFrameFormat);
        if (addonFormat == kDxgiFormatR8G8B8A8Unorm) {
            preferredUnorm = kDxgiFormatR8G8B8A8Unorm;
            preferredSrgb = kDxgiFormatR8G8B8A8UnormSrgb;
        } else if (addonFormat == kDxgiFormatB8G8R8A8Unorm) {
            preferredUnorm = kDxgiFormatB8G8R8A8Unorm;
            preferredSrgb = kDxgiFormatB8G8R8A8UnormSrgb;
        } else {
            preferredUnorm = addonFormat;
            preferredSrgb = addonFormat; // no known _SRGB counterpart - use as-is
            Log_Printf("XRBridge: D3D12 addon bridge reports an unrecognized format (%lld) - using it exactly with no _SRGB upgrade",
                static_cast<long long>(addonFormat));
        }
    }

    bool foundSrgb = false;
    for (int64_t f : formats) {
        if (f == preferredSrgb) {
            chosenFormat = f;
            foundSrgb = true;
            break;
        }
    }
    if (!foundSrgb) {
        for (int64_t f : formats) {
            if (f == preferredUnorm) {
                chosenFormat = f;
                break;
            }
        }
        Log_Printf("XRBridge: WARNING - runtime doesn't list the preferred sRGB format (%lld), using format %lld instead - colors may be washed out or off",
            static_cast<long long>(preferredSrgb), static_cast<long long>(chosenFormat));
    }

    (void)d3d9Format;
    g_xrSwapchainFormat = chosenFormat;
    if (!CreateEyeSwapchains(eyeWidth, eyeHeight))
        return false;

    Log_Printf("XRBridge: session + swapchains ready");
    return true;
}

// One swapchain per eye at the size we render. Split out of session creation
// (2026-09-14) so the swapchains can be rebuilt when the render size changes
// between VR on and off, without tearing the session down.
bool CreateEyeSwapchains(UINT eyeWidth, UINT eyeHeight)
{
    const int64_t chosenFormat = g_xrSwapchainFormat;
    XrResult r = XR_SUCCESS;
    // 2026-07-29: allocate the swapchain at the runtime's OWN recommended
    // size (queried in InitOpenXRInstanceAndSystem), not just our rendered
    // content size - suspected the runtime treats a far-below-recommended
    // swapchain as an atypical/legacy client and caps frame rate as a
    // result (see project memory). Our actual rendered content still only
    // fills a g_eyeWidth x g_eyeHeight sub-rectangle of it (copied via
    // CopySubresourceRegion below, and the composition layer's imageRect
    // stays exactly that size) - this tests swapchain size in isolation
    // without changing render resolution/cost at all.
    //
    // 2026-09-12: that experiment is being REVERSED, because it now looks
    // like the cause of a cap rather than a cure for one. Measured in VR on
    // Virtual Desktop: 40 fps against a 90 Hz headset, VD reporting 100 ms
    // end-to-end, with xrEndFrame alone taking 13-14 ms while every copy took
    // 0.01 ms and acquire/wait took 0.00. Nothing on our side is slow - the
    // compositor is. And no wonder: the runtime recommends 2496x2688, so each
    // eye's images were 6.7 MP of which our 960x1080 content filled about 8%,
    // and a wireless streamer had to encode all of it every frame. Sizing the
    // swapchain to the content we actually render leaves the visible result
    // identical (the compositor was upscaling that same sub-rectangle either
    // way) while cutting what it has to move by more than 10x.
    //
    // Flip this to true to restore the oversized behaviour for comparison.
    constexpr bool kOversizeSwapchainToRecommended = false;
    const UINT swapchainW = kOversizeSwapchainToRecommended ? (std::max)(eyeWidth, g_recommendedEyeWidth) : eyeWidth;
    const UINT swapchainH = kOversizeSwapchainToRecommended ? (std::max)(eyeHeight, g_recommendedEyeHeight) : eyeHeight;
    for (int eye = 0; eye < 2; ++eye) {
        XrSwapchainCreateInfo scInfo{ XR_TYPE_SWAPCHAIN_CREATE_INFO };
        scInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
        scInfo.format = chosenFormat;
        scInfo.sampleCount = 1;
        scInfo.width = swapchainW;
        scInfo.height = swapchainH;
        scInfo.faceCount = 1;
        scInfo.arraySize = 1;
        scInfo.mipCount = 1;
        r = xrCreateSwapchain(g_xrSession, &scInfo, &g_xrSwapchain[eye]);
        if (XR_FAILED(r)) {
            Log_Printf("XRBridge: xrCreateSwapchain(%s) failed -> %s", eye == 0 ? "left" : "right", XrResultName(r));
            return false;
        }

        uint32_t imageCount = 0;
        xrEnumerateSwapchainImages(g_xrSwapchain[eye], 0, &imageCount, nullptr);
        g_xrSwapchainImages[eye].resize(imageCount, XrSwapchainImageD3D11KHR{ XR_TYPE_SWAPCHAIN_IMAGE_D3D11_KHR });
        r = xrEnumerateSwapchainImages(g_xrSwapchain[eye], imageCount, &imageCount,
            reinterpret_cast<XrSwapchainImageBaseHeader*>(g_xrSwapchainImages[eye].data()));
        if (XR_FAILED(r)) {
            Log_Printf("XRBridge: xrEnumerateSwapchainImages(%s) failed -> %s", eye == 0 ? "left" : "right", XrResultName(r));
            return false;
        }
        Log_Printf("XRBridge: swapchain %s ready - %u images at %ux%u (content %ux%u), format=%lld",
            eye == 0 ? "left" : "right", imageCount, swapchainW, swapchainH, eyeWidth, eyeHeight,
            static_cast<long long>(chosenFormat));
    }
    return true;
}

void DestroyEyeSwapchains()
{
    for (int eye = 0; eye < 2; ++eye) {
        if (g_xrSwapchain[eye] != XR_NULL_HANDLE) {
            xrDestroySwapchain(g_xrSwapchain[eye]);
            g_xrSwapchain[eye] = XR_NULL_HANDLE;
        }
        g_xrSwapchainImages[eye].clear();
        for (auto& id : g_imagePoseId[eye])
            id = 0;
    }
}

// ---- Frame submission (synchronous, from the game's own EndScene) -------

// 2026-07-29: NOT the display rate (1000/90) on purpose - see
// ShouldCopyThisCall's comment. Oversampling the copy relative to the
// independent ~90Hz submit thread avoids the two free-running clocks
// beating against each other and reusing stale eye textures.
// Back to 400 Hz, and this time it is measured rather than assumed
// (2026-09-12). Three configurations, from the "image age at submit" line:
//   waiting for the consumer, 400 Hz cap : 59 ms avg, 118 worst
//   no wait, 400 Hz cap                  : 36 ms avg,  57 worst
//   no wait, 120 Hz cap                  : 44-47 ms avg, and MICROSTUTTER
// The 120 Hz cap looked principled - why produce faster than the headset
// consumes - but it recreated exactly what the original oversampling existed
// to avoid: two free-running clocks beating against each other. Oversampling
// costs some redundant copies and buys steady, fresh frames. Keep it.
double g_targetFrameIntervalMs = 1000.0 / 400.0;
bool g_xrThreadStarted = false;
HANDLE g_xrThread = nullptr; // 2026-07-29: dedicated submit thread, see EnsureXrThreadStarted

// Non-zero while F7 is on but the runtime has not answered yet. See the note
// at the failure path: SteamVR answers the first xrCreateInstance with
// INSTANCE_LOST and then goes off to start vrserver.
unsigned long long g_xrWaitingUntilMs = 0;

void PumpXrEvents()
{
    XrEventDataBuffer event{ XR_TYPE_EVENT_DATA_BUFFER };
    while (xrPollEvent(g_xrInstance, &event) == XR_SUCCESS) {
        if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            const auto& stateEvent = reinterpret_cast<const XrEventDataSessionStateChanged&>(event);
            g_xrSessionState.store(static_cast<int>(stateEvent.state), std::memory_order_relaxed);
            Log_Printf("XRBridge: session state -> %d", static_cast<int>(stateEvent.state));
            if (stateEvent.state == XR_SESSION_STATE_READY && !g_xrSessionRunning) {
                XrSessionBeginInfo beginInfo{ XR_TYPE_SESSION_BEGIN_INFO };
                beginInfo.primaryViewConfigurationType = kDiagnosticViewConfigType;
                XrResult r = xrBeginSession(g_xrSession, &beginInfo);
                Log_Printf("XRBridge: xrBeginSession -> %s", XR_SUCCEEDED(r) ? "OK" : XrResultName(r));
                g_xrSessionRunning = XR_SUCCEEDED(r);

                if (g_xrSessionRunning && g_displayRefreshRateExtSupported) {
                    uint32_t rateCount = 0;
                    g_xrEnumerateDisplayRefreshRatesFB(g_xrSession, 0, &rateCount, nullptr);
                    std::vector<float> rates(rateCount);
                    if (rateCount > 0)
                        g_xrEnumerateDisplayRefreshRatesFB(g_xrSession, rateCount, &rateCount, rates.data());
                    std::string rateList;
                    char rateBuf[32];
                    for (float rate : rates) {
                        _snprintf_s(rateBuf, sizeof(rateBuf), _TRUNCATE, "%.1f ", rate);
                        rateList += rateBuf;
                    }
                    Log_Printf("XRBridge: available display refresh rates: %s", rateList.c_str());

                    float activeRate = 0.0f;
                    if (g_xrGetDisplayRefreshRateFB && XR_SUCCEEDED(g_xrGetDisplayRefreshRateFB(g_xrSession, &activeRate))
                        && activeRate > 0.0f) {
                        g_requestedRefreshHz.store(activeRate, std::memory_order_relaxed);
                        Log_Printf("XRBridge: keeping headset refresh rate at %.1f Hz", activeRate);
                    }
                }

                // 2026-07-29: adb logcat caught VirtualDesktop.Android (the
                // on-device half of the runtime) explicitly setting its own
                // CPU perf level to "sustained low" via this exact extension
                // right at session start, held for an entire test that
                // stayed capped at 22.22ms/45Hz - see project memory. Ask
                // for BOOST on both domains ourselves, as the other
                // connected OpenXR client, to see if it overrides or merges
                // with VD's own default.
                if (g_xrSessionRunning && g_perfSettingsExtSupported) {
                    XrResult rrCpu = g_xrPerfSettingsSetPerformanceLevelEXT(
                        g_xrSession, XR_PERF_SETTINGS_DOMAIN_CPU_EXT, XR_PERF_SETTINGS_LEVEL_BOOST_EXT);
                    Log_Printf("XRBridge: xrPerfSettingsSetPerformanceLevelEXT(cpu, boost) -> %s",
                        XR_SUCCEEDED(rrCpu) ? "OK" : XrResultName(rrCpu));
                    XrResult rrGpu = g_xrPerfSettingsSetPerformanceLevelEXT(
                        g_xrSession, XR_PERF_SETTINGS_DOMAIN_GPU_EXT, XR_PERF_SETTINGS_LEVEL_BOOST_EXT);
                    Log_Printf("XRBridge: xrPerfSettingsSetPerformanceLevelEXT(gpu, boost) -> %s",
                        XR_SUCCEEDED(rrGpu) ? "OK" : XrResultName(rrGpu));
                }
            } else if (stateEvent.state == XR_SESSION_STATE_STOPPING && g_xrSessionRunning) {
                xrEndSession(g_xrSession);
                g_xrSessionRunning = false;
                g_xrShouldRender.store(false, std::memory_order_release);
                SignalXrFrameTick(false);
                Log_Printf("XRBridge: xrEndSession called (STOPPING)");
            }
        } else if (event.type == XR_TYPE_EVENT_DATA_DISPLAY_REFRESH_RATE_CHANGED_FB) {
            const auto& rrEvent = reinterpret_cast<const XrEventDataDisplayRefreshRateChangedFB&>(event);
            if (rrEvent.toDisplayRefreshRate > 0.0f) {
                g_requestedRefreshHz.store(rrEvent.toDisplayRefreshRate, std::memory_order_relaxed);
                g_periodRingPos = 0;
                g_periodRingCount = 0;
                g_nominalPeriodMs.store(1000.0f / rrEvent.toDisplayRefreshRate, std::memory_order_relaxed);
                Log_Printf("XRBridge: headset refresh rate changed %.1f -> %.1f Hz",
                    rrEvent.fromDisplayRefreshRate, rrEvent.toDisplayRefreshRate);
            }
        } else if (event.type == XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING) {
            const auto& spaceEvent = reinterpret_cast<const XrEventDataReferenceSpaceChangePending&>(event);
            if (spaceEvent.referenceSpaceType == XR_REFERENCE_SPACE_TYPE_LOCAL) {
                g_pendingSystemRecenter = true;
                g_pendingSystemRecenterTime = spaceEvent.changeTime;
                g_pendingSystemRecenterMs = GetTickCount64();
                g_pendingSystemRecenterDelayFrames = (spaceEvent.changeTime == 0) ? 2 : 0;
                Log_Printf("XRBridge: OpenXR LOCAL reference space recenter pending (changeTime=%lld) - "
                           "will lock height and view on next focused frame",
                           static_cast<long long>(spaceEvent.changeTime));
            } else {
                Log_Printf("XRBridge: OpenXR reference space changed (type=%d) - preserving roomscale anchor",
                           static_cast<int>(spaceEvent.referenceSpaceType));
                // Do NOT trigger recenter on STAGE-only chaperone / OVRAS updates:
                // those shift STAGE without user recentering and would reset roomscale/lean anchors.
            }
        }
        event = { XR_TYPE_EVENT_DATA_BUFFER };
    }
}

// 2026-07-29: was briefly made synchronous (called directly from the
// game's own EndScene, one call per real game frame) to test whether the
// old ~45Hz predictedDisplayPeriod cap was tied to running on a decoupled
// thread, matching REFramework's pattern. That theory was refuted (see
// project memory) and the cap later disappeared for unrelated reasons -
// but the synchronous design turned out to have its own real cost: since
// xrWaitFrame's per-call block duration is genuinely jittery frame to
// frame (observed bouncing between ~0ms and 5-10ms against an 11.11ms
// target, even in otherwise-healthy sessions), and the whole submission
// sequence ran directly inside the game's render thread, that jitter
// became the game's OWN frame pacing in real time - with nothing to
// smooth it out. User-reported symptom: visible stutter/judder (not lag),
// consistent with frame-to-frame timing variance rather than a throughput
// problem. Restoring a dedicated thread (see XrSubmitThreadProc below) so
// the game can render at its own pace into the double-buffer and a
// separate thread submits to the compositor on its own cadence - jitter
// in the runtime's own wake-up timing no longer propagates directly into
// what the game (and therefore the headset) feels frame to frame.
void XrSubmitOneFrame()
{
    static UINT64 iterCount = 0;

    // Periodic (non-exhausting) logging gate for this whole call - see
    // ScopedTimer's bool constructor. Every ScopedTimer below shares this
    // same flag so one logged call shows the full breakdown together, and
    // it keeps firing every 30th call for the entire session lifetime
    // instead of going silent after a fixed budget runs out.
    ++iterCount;
    const bool logThisIteration = (RE5VR_DIAGNOSTICS != 0) && (iterCount % 30 == 0);

    {
        ScopedTimer t("PumpXrEvents", logThisIteration);
        StallWatch sw("pumping runtime events");
        PumpXrEvents();
    }
    if (!g_xrSessionRunning)
        return;

    XrFrameWaitInfo waitInfo{ XR_TYPE_FRAME_WAIT_INFO };
    XrFrameState frameState{ XR_TYPE_FRAME_STATE };
    XrResult r;
    {
        ScopedTimer t("xrWaitFrame", logThisIteration);
        StallWatch sw("waiting for the runtime frame");
        r = xrWaitFrame(g_xrSession, &waitInfo, &frameState);
        if (XR_SUCCEEDED(r)) {
            const float periodMs = static_cast<float>(frameState.predictedDisplayPeriod) / 1000000.0f;
            g_statusPredictedPeriodMs.store(periodMs, std::memory_order_relaxed);
            g_xrShouldRender.store(frameState.shouldRender != XR_FALSE, std::memory_order_release);
            if (periodMs >= 5.0f && periodMs <= 25.0f) {
                g_periodRing[g_periodRingPos] = periodMs;
                g_periodRingPos = (g_periodRingPos + 1) % 9;
                if (g_periodRingCount < 9)
                    ++g_periodRingCount;
                float sorted[9];
                for (int k = 0; k < g_periodRingCount; ++k)
                    sorted[k] = g_periodRing[k];
                std::sort(sorted, sorted + g_periodRingCount);
                g_nominalPeriodMs.store(sorted[g_periodRingCount / 3], std::memory_order_relaxed);
            }
            static ULONGLONG s_rateStartMs = 0;
            static unsigned s_rateFrames = 0;
            const ULONGLONG rateNowMs = GetTickCount64();
            if (!s_rateStartMs)
                s_rateStartMs = rateNowMs;
            ++s_rateFrames;
            if (rateNowMs - s_rateStartMs >= 1000) {
                g_statusSubmitHz.store(s_rateFrames * 1000.0f / static_cast<float>(rateNowMs - s_rateStartMs),
                    std::memory_order_relaxed);
                s_rateStartMs = rateNowMs;
                s_rateFrames = 0;
            }
        }
    }
    if (XR_FAILED(r)) {
        Log_Printf("XRBridge: xrWaitFrame failed -> %s", XrResultName(r));
        return;
    }
        // Motion controllers are synced inside `haveViews` once dashboard STAGE
        // compensation is up to date (or right before xrEndFrame if !haveViews).
        bool syncedInputThisFrame = false;

        if (frameState.shouldRender)
            ++g_realContentFrameCount;
        const bool placeholderMode = kDiagnosticPlaceholderMode &&
            g_realContentFrameCount > 0 && g_realContentFrameCount <= kPlaceholderModeFrames;
        if (placeholderMode && !g_placeholderModeEverActive) {
            g_placeholderModeEverActive = true;
            Log_Printf("XRBridge: placeholder diagnostic window STARTED (frame %d/%d) - submitting blank layers, watch predictedDisplayPeriod",
                g_realContentFrameCount, kPlaceholderModeFrames);
        } else if (!placeholderMode && g_placeholderModeEverActive && g_realContentFrameCount == kPlaceholderModeFrames + 1) {
            Log_Printf("XRBridge: placeholder diagnostic window ENDED - back to real content, watch predictedDisplayPeriod for any change");
        }
        // Dense (every-frame) logging through the whole diagnostic window
        // plus a short tail after it ends - the periodic 30-frame gate
        // (logThisIteration) is fine for general steady-state monitoring but
        // would miss the exact transition moments that matter most here.
        const bool densePlaceholderLogging = kDiagnosticPlaceholderMode &&
            g_realContentFrameCount > 0 && g_realContentFrameCount <= (kPlaceholderModeFrames + 30);
        if (logThisIteration || densePlaceholderLogging) {
            Log_Printf("XRBridge: frameState predictedDisplayPeriod=%.2fms shouldRender=%d placeholderMode=%d frameNum=%d",
                static_cast<double>(frameState.predictedDisplayPeriod) / 1000000.0,
                frameState.shouldRender, placeholderMode ? 1 : 0, g_realContentFrameCount);
        }

        XrFrameBeginInfo beginInfo{ XR_TYPE_FRAME_BEGIN_INFO };
        {
            ScopedTimer t("xrBeginFrame", logThisIteration);
            StallWatch sw("beginning the runtime frame");
            r = xrBeginFrame(g_xrSession, &beginInfo);
        }
        if (XR_FAILED(r)) {
            Log_Printf("XRBridge: xrBeginFrame failed -> %s", XrResultName(r));
            return;
        }

        XrView views[2] = { { XR_TYPE_VIEW }, { XR_TYPE_VIEW } };
        XrCompositionLayerProjectionView projViews[2] = {};
        uint32_t viewCount = 0;
        bool haveViews = false;
        if (frameState.shouldRender) {
            XrViewLocateInfo locateInfo{ XR_TYPE_VIEW_LOCATE_INFO };
            locateInfo.viewConfigurationType = kDiagnosticViewConfigType;
            locateInfo.displayTime = frameState.predictedDisplayTime;
            locateInfo.space = g_xrLocalSpace;
            XrViewState viewState{ XR_TYPE_VIEW_STATE };
            {
                ScopedTimer t("xrLocateViews", logThisIteration);
                StallWatch sw("locating the head");
                r = xrLocateViews(g_xrSession, &locateInfo, &viewState, 2, &viewCount, views);
            }
            haveViews = XR_SUCCEEDED(r) && viewCount >= 1;
            // xrLocateViews can SUCCEED with orientation not yet actually
            // tracked (this is exactly the normal ~400+ frame window right
            // after xrBeginSession where xrEndFrame itself returns
            // XR_ERROR_POSE_INVALID - see openxr_bridge.h). Without this
            // check, the recenter-on-enable logic below could capture that
            // untracked placeholder pose as an eye's permanent reference
            // orientation - and since the runtime's placeholder isn't
            // guaranteed identical between the two eyes, this produced a
            // real observed bug: one eye landing dozens of degrees
            // "cockeyed" while the other looked fine, baked in permanently
            // for the rest of that XR session. Requiring ORIENTATION_VALID
            // alone (first attempt, 2026-07-28) did NOT fix this in
            // practice - the runtime evidently reports VALID (a
            // well-defined, non-NaN value) well before TRACKED (that value
            // being real, live tracking rather than a default/predicted
            // placeholder), so also require TRACKED before trusting the
            // pose enough to capture as a reference.
            const bool orientationValid = haveViews &&
                (viewState.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) != 0 &&
                (viewState.viewStateFlags & XR_VIEW_STATE_ORIENTATION_TRACKED_BIT) != 0;

            if (haveViews) {
                // Built locally and published in one go under the lock: the
                // render thread reads these on its own schedule and must
                // never see half of one pose and half of the next. (This
                // thread is the only writer, so reading them here is safe.)
                XRBridgeEyeView next[2];
                std::memcpy(next, g_eyeViews, sizeof(next));
                const bool positionValid = haveViews &&
                    (viewState.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) != 0 &&
                    (viewState.viewStateFlags & XR_VIEW_STATE_POSITION_TRACKED_BIT) != 0;

                const int rightIdx = (viewCount >= 2) ? 1 : 0;
                float eyePos[2][3] = {
                    { views[0].pose.position.x, views[0].pose.position.y, views[0].pose.position.z },
                    { views[rightIdx].pose.position.x, views[rightIdx].pose.position.y, views[rightIdx].pose.position.z }
                };
                Mat3 eyeMat[2] = { Mat3Identity(), Mat3Identity() };
                bool eyePoseUsable[2] = { false, false };
                for (int eye = 0; eye < static_cast<int>(viewCount) && eye < 2; ++eye) {
                    const XrQuaternionf& eq = views[eye].pose.orientation;
                    const float qLenSq = eq.x * eq.x + eq.y * eq.y + eq.z * eq.z + eq.w * eq.w;
                    eyePoseUsable[eye] = orientationValid && qLenSq > 0.5f && g_framesSincePoseLock >= kPoseSettleFrames;
                    if (eyePoseUsable[eye])
                        eyeMat[eye] = QuaternionToMat3(eq.x, eq.y, eq.z, eq.w);
                }

                bool recenteredThisFrame = g_recenterRequested.exchange(false, std::memory_order_acquire);
                if (recenteredThisFrame) {
                    g_haveEyeReference[0] = false;
                    g_haveEyeReference[1] = false;
                    ResetDashboardCompensation();
                    g_pendingSystemRecenter = false;
                    g_pendingSystemRecenterTime = 0;
                }

                // Compensate temporary OVRAS / SteamVR STAGE rotation and origin shifts when
                // opening the SteamVR dashboard so gameplay views, hands, and trackers never
                // snap or stretch across the map. Raw views[eye].pose stays untouched for xrEndFrame.
                if (!recenteredThisFrame && eyePoseUsable[0] && g_haveEyeReference[0]) {
                    const Mat3 curYawRef = YawOnlyReference(eyeMat[0]);
                    const float curMidPos[3] = {
                        (eyePos[0][0] + eyePos[rightIdx][0]) * 0.5f,
                        (eyePos[0][1] + eyePos[rightIdx][1]) * 0.5f,
                        (eyePos[0][2] + eyePos[rightIdx][2]) * 0.5f
                    };
                    const int curState = g_xrSessionState.load(std::memory_order_relaxed);
                    const ULONGLONG nowDash = GetTickCount64();

                    if (g_dashCompActive) {
                        DashCompState curComp{};
                        curComp.active = true;
                        curComp.q = g_dashCompQ;
                        std::memcpy(curComp.visOrigin, g_dashVisPosOrigin, sizeof(curComp.visOrigin));
                        std::memcpy(curComp.focusOrigin, g_dashFocusPosOrigin, sizeof(curComp.focusOrigin));

                        const Mat3 compYawRef = Mat3Multiply(curYawRef, g_dashCompQ);
                        float compMidPos[3] = { curMidPos[0], curMidPos[1], curMidPos[2] };
                        ApplyDashCompTransform(curComp, compMidPos, nullptr);

                        const float errYawRaw = YawAngleDiffDeg(curYawRef, g_lastCompYawRef);
                        const float errYawComp = YawAngleDiffDeg(compYawRef, g_lastCompYawRef);
                        const float errPosRaw = Dist3D(curMidPos, g_lastCompPos);
                        const float errPosComp = Dist3D(compMidPos, g_lastCompPos);

                        const bool yawCloserRaw = (errYawRaw + 5.0f < errYawComp);
                        const bool posCloserRaw = positionValid && g_havePrevRawPos && (errPosRaw + 0.25f < errPosComp);
                        const bool yawOkRaw = (errYawRaw <= errYawComp + 5.0f);
                        const bool posOkRaw = !positionValid || !g_havePrevRawPos || (errPosRaw <= errPosComp + 0.25f);
                        const bool restored = (yawCloserRaw && posOkRaw) || (posCloserRaw && yawOkRaw);

                        bool timedOut = false;
                        if (curState == XR_SESSION_STATE_FOCUSED) {
                            if (!g_dashReturnFocusedMs)
                                g_dashReturnFocusedMs = nowDash;
                            timedOut = (nowDash - g_dashReturnFocusedMs > 500);
                        } else {
                            g_dashReturnFocusedMs = 0;
                        }

                        if (restored || timedOut) {
                            g_dashCompActive = false;
                            g_dashReturnFocusedMs = 0;
                            Log_Printf("XRBridge: dashboard closed and STAGE restored (%s) - resumed native pose",
                                restored ? "matched" : "timeout");
                        }
                    } else {
                        g_dashReturnFocusedMs = 0;
                        if (g_havePrevRaw && curState != XR_SESSION_STATE_FOCUSED) {
                            const float dYaw = YawAngleDiffDeg(curYawRef, g_prevRawYawRef);
                            const float dPos = (positionValid && g_havePrevRawPos)
                                ? Dist3D(curMidPos, g_prevRawPos)
                                : 0.0f;
                            if (dYaw > 8.0f || dPos > 0.25f) {
                                g_dashCompQ = Mat3Multiply(Mat3Transpose(curYawRef), g_prevRawYawRef);
                                if (positionValid && g_havePrevRawPos) {
                                    std::memcpy(g_dashVisPosOrigin, curMidPos, sizeof(g_dashVisPosOrigin));
                                    std::memcpy(g_dashFocusPosOrigin, g_prevRawPos, sizeof(g_dashFocusPosOrigin));
                                    std::memcpy(g_lastCompPos, g_prevRawPos, sizeof(g_lastCompPos));
                                } else {
                                    std::memset(g_dashVisPosOrigin, 0, sizeof(g_dashVisPosOrigin));
                                    std::memset(g_dashFocusPosOrigin, 0, sizeof(g_dashFocusPosOrigin));
                                    std::memset(g_lastCompPos, 0, sizeof(g_lastCompPos));
                                }
                                g_lastCompYawRef = g_prevRawYawRef;
                                g_dashCompActive = true;
                                g_dashReturnFocusedMs = 0;
                                Log_Printf("XRBridge: dashboard STAGE shift detected (dYaw=%.1f deg, dPos=%.2f m) - "
                                           "holding gameplay orientation",
                                    dYaw, dPos);
                            }
                        }
                    }

                    g_prevRawYawRef = curYawRef;
                    g_havePrevRaw = true;
                    if (positionValid) {
                        std::memcpy(g_prevRawPos, curMidPos, sizeof(g_prevRawPos));
                        g_havePrevRawPos = true;
                    }

                    if (g_pendingSystemRecenter && curState == XR_SESSION_STATE_FOCUSED
                        && positionValid && eyePoseUsable[0] && !g_dashCompActive) {
                        if (g_pendingSystemRecenterDelayFrames > 0) {
                            --g_pendingSystemRecenterDelayFrames;
                        } else if (g_pendingSystemRecenterTime == 0
                            || frameState.predictedDisplayTime >= g_pendingSystemRecenterTime
                            || (nowDash - g_pendingSystemRecenterMs > 300)) {
                            g_pendingSystemRecenter = false;
                            g_pendingSystemRecenterTime = 0;
                            recenteredThisFrame = true;
                            g_haveEyeReference[0] = false;
                            g_haveEyeReference[1] = false;
                            ResetDashboardCompensation();
                            Log_Printf("XRBridge: applying OpenXR LOCAL system recenter (height, roomscale, forward)");
                        }
                    }

                    if (!recenteredThisFrame) {
                        DashCompState pubComp{};
                        if (g_dashCompActive) {
                            pubComp.active = true;
                            pubComp.q = g_dashCompQ;
                            std::memcpy(pubComp.visOrigin, g_dashVisPosOrigin, sizeof(pubComp.visOrigin));
                            std::memcpy(pubComp.focusOrigin, g_dashFocusPosOrigin, sizeof(pubComp.focusOrigin));
                        }
                        AcquireSRWLockExclusive(&g_dashCompLock);
                        g_dashCompPublished = pubComp;
                        ReleaseSRWLockExclusive(&g_dashCompLock);

                        if (g_dashCompActive) {
                            for (int eye = 0; eye < static_cast<int>(viewCount) && eye < 2; ++eye) {
                                ApplyDashCompTransform(pubComp,
                                    positionValid ? eyePos[eye] : nullptr,
                                    eyePoseUsable[eye] ? eyeMat[eye].m : nullptr);
                            }
                            g_lastCompYawRef = YawOnlyReference(eyeMat[0]);
                            if (positionValid) {
                                for (int c = 0; c < 3; ++c)
                                    g_lastCompPos[c] = (eyePos[0][c] + eyePos[rightIdx][c]) * 0.5f;
                            }
                        }
                    }
                }

                // Sync controllers AFTER updating g_dashCompPublished so hands/trackers share
                // the exact same compensated STAGE frame as the HMD eyes.
                XrInput_Sync(g_xrSession, g_xrLocalSpace, frameState.predictedDisplayTime);
                syncedInputThisFrame = true;

                for (int eye = 0; eye < static_cast<int>(viewCount); ++eye) {
                    if (positionValid) {
                        const float px = eyePos[eye][0];
                        const float py = eyePos[eye][1];
                        const float pz = eyePos[eye][2];
                        const bool isZero = (std::fabs(px) < 1e-4f && std::fabs(py) < 1e-4f && std::fabs(pz) < 1e-4f);
                        if (!isZero || g_framesSincePoseLock < kPoseSettleFrames) {
                            next[eye].positionMeters[0] = px;
                            next[eye].positionMeters[1] = py;
                            next[eye].positionMeters[2] = pz;
                        }
                    }

                    const XrQuaternionf& q = views[eye].pose.orientation;
                    const bool poseUsable = eyePoseUsable[eye];

                    if (poseUsable) {
                        const Mat3 nowMat = eyeMat[eye];
                        if (!g_haveEyeReference[eye]) {
                            g_eyeReference[eye] = YawOnlyReference(nowMat);
                            g_haveEyeReference[eye] = true;
                            // NOTE: XrViewStateFlags is a 64-bit XrFlags64 -
                            // must NOT be passed to a 32-bit %X on this
                            // Win32 build (cdecl varargs are pushed by
                            // exact type size; a 64-bit arg where a 32-bit
                            // one is expected misaligns every following
                            // vararg on the stack). This bug was
                            // responsible for an earlier misdiagnosis - the
                            // quat values this line printed before the
                            // cast was added were garbage read from the
                            // wrong stack offset, not the real quaternion.
                            Log_Printf("XRBridge: eye %d reference orientation captured (flags=0x%016llX, quat=%.4f,%.4f,%.4f,%.4f)",
                                eye, static_cast<unsigned long long>(viewState.viewStateFlags), q.x, q.y, q.z, q.w);
                        }
                        Mat3 delta = Mat3Multiply(nowMat, Mat3Transpose(g_eyeReference[eye]));
                        // Head-rotation gain (2026-09-12). The user wants a
                        // smaller neck turn to cover more world - "what if we
                        // add more to it". Applied HERE, at the one place the
                        // delta is published, so the eye matrices and F9's
                        // head-follow scale together and can never disagree.
                        const float gain = g_headRotationGain.load(std::memory_order_relaxed);
                        if (std::fabs(gain - 1.0f) > 1e-3f)
                            delta = ScaleRotation(delta, gain);

                        // Latency prediction (2026-09-12). Unifying the pose
                        // snapshots killed the overshoot-and-snap, but the
                        // view still drags at normal turning speed: the frame
                        // you see was rendered from where your head WAS, and
                        // this pipeline is deep - game, dgVoodoo, D3D12 addon,
                        // shared texture, submit thread, compositor. So take
                        // the rotation since the last publish as the current
                        // angular velocity and extrapolate it forward by
                        // g_headPredictMs. Home / End tune it live; 0 is off.
                        const float predictMs = g_headPredictMs.load(std::memory_order_relaxed);
                        if (predictMs > 0.1f) {
                            const double nowMs = NowMillis();
                            HeadPredictState& hp = g_headPredict[eye];
                            const double stepMs = nowMs - hp.lastMs;
                            if (hp.valid && stepMs > 0.2 && stepMs < 100.0) {
                                // Angular velocity of the head, as an
                                // axis-angle vector in radians per ms, then
                                // smoothed - one raw step is far too noisy to
                                // extrapolate tens of milliseconds from.
                                const Mat3 increment = Mat3Multiply(delta, Mat3Transpose(hp.last));
                                float axis[3];
                                float angle = 0.0f;
                                Mat3ToAxisAngle(increment, axis, &angle);
                                const float rate = angle / static_cast<float>(stepMs);
                                for (int i = 0; i < 3; ++i) {
                                    const float sample = axis[i] * rate;
                                    hp.omega[i] += (sample - hp.omega[i]) * kHeadOmegaSmoothing;
                                }

                                const float speed = std::sqrt(hp.omega[0] * hp.omega[0] +
                                    hp.omega[1] * hp.omega[1] + hp.omega[2] * hp.omega[2]);
                                if (speed > 1e-6f) {
                                    const float dir[3] = { hp.omega[0] / speed, hp.omega[1] / speed, hp.omega[2] / speed };
                                    const Mat3 ahead = AxisAngleToMat3(dir, speed * predictMs);
                                    hp.last = delta;
                                    hp.lastMs = nowMs;
                                    delta = Mat3Multiply(ahead, delta);
                                } else {
                                    hp.last = delta;
                                    hp.lastMs = nowMs;
                                }
                            } else {
                                hp.last = delta;
                                hp.lastMs = nowMs;
                                hp.valid = true;
                            }
                        }
                        std::memcpy(next[eye].rotationDelta, delta.m, sizeof(delta.m));

                        // DIAGNOSTIC (2026-07-28): the 90-frame settle delay
                        // (see g_framesSincePoseLock) eliminated the huge
                        // one-frame spike seen before (136 degrees), but a
                        // real several-degree jitter (2.5-9 degrees/frame)
                        // persisted for the entire first 20 logged samples
                        // (~500ms) after settling - open question: does this
                        // decay toward 0 given more time, or is it a
                        // continuous characteristic of how this runtime
                        // delivers poses at the already-degraded ~40Hz
                        // frame rate? The first 20 log every single frame
                        // for fine detail near the start; after that, log
                        // every 30th frame indefinitely so a longer test
                        // run shows the trend instead of just the opening
                        // burst.
#if RE5VR_DIAGNOSTICS
                        ++g_deltaLogCount[eye];
                        if (g_deltaLogCount[eye] <= 20 || g_deltaLogCount[eye] % 30 == 0) {
                            float trace = delta.m[0] + delta.m[4] + delta.m[8];
                            if (trace > 3.0f) trace = 3.0f;
                            if (trace < -1.0f) trace = -1.0f;
                            const float angleDeg = std::acos((trace - 1.0f) * 0.5f) * (180.0f / 3.14159265f);
                            Log_Printf("XRBridge: eye %d delta #%d angle=%.2fdeg row0=(%.3f,%.3f,%.3f) row1=(%.3f,%.3f,%.3f) row2=(%.3f,%.3f,%.3f)",
                                eye, g_deltaLogCount[eye], angleDeg,
                                delta.m[0], delta.m[1], delta.m[2],
                                delta.m[3], delta.m[4], delta.m[5],
                                delta.m[6], delta.m[7], delta.m[8]);
                        }
#endif
                    } else if (!g_haveEyeReference[eye]) {
                        // No reference yet and this frame's orientation
                        // isn't trustworthy either - report identity rather
                        // than risk it. If we DO already have a reference,
                        // this is just a brief mid-session tracking loss -
                        // leave rotationDelta as whatever it was last frame
                        // instead of overwriting with an untrustworthy one.
                        const Mat3 identity = Mat3Identity();
                        std::memcpy(next[eye].rotationDelta, identity.m, sizeof(identity.m));
                    }

                    next[eye].angleLeft = views[eye].fov.angleLeft;
                    next[eye].angleRight = views[eye].fov.angleRight;
                    next[eye].angleUp = views[eye].fov.angleUp;
                    next[eye].angleDown = views[eye].fov.angleDown;
                }
                // Stamp this locate's raw poses into the ring before
                // publishing the derived views, so the id the render thread
                // is about to read always resolves to a complete entry.
                const XRBridgePoseId poseId = g_nextPoseId.fetch_add(1, std::memory_order_relaxed);
                RenderedPose& entry = g_poseRing[poseId % kPoseRingSize];
                entry.id.store(0, std::memory_order_relaxed); // mark incomplete while writing
                for (int eye = 0; eye < 2; ++eye) {
                    entry.pose[eye] = views[eye].pose;
                    entry.fov[eye] = views[eye].fov;
                }
                entry.publishedMs = NowMillis();
                entry.id.store(poseId, std::memory_order_release);

                // The id goes in under the SAME lock as the views it belongs
                // to (2026-09-16). It used to be published after the lock was
                // released, so a reader could take views from pose N and then
                // read the id as N+1 - drawing the picture with one head
                // rotation and telling the runtime it was another. The
                // compositor then corrected by a whole pose step too much,
                // once per game frame, by an amount that grows with head
                // speed: jitter when you turn your head, nothing when you sit
                // still, and nothing when the stick does the turning.
                // Quest 3 Inside-Out Upper Body Tracking (XR_FB_body_tracking + 3-point biomechanical estimator):
                XRBridgeUpperBodyPose nextUb = {};
                if (g_xrBodyTracker != XR_NULL_HANDLE && g_xrLocateBodyJointsFB != nullptr) {
                    XrBodyJointLocationFB btJoints[XR_BODY_JOINT_COUNT_FB] = {};
                    XrBodyJointLocationsFB btLocations{ XR_TYPE_BODY_JOINT_LOCATIONS_FB };
                    btLocations.jointCount = XR_BODY_JOINT_COUNT_FB;
                    btLocations.jointLocations = btJoints;
                    XrBodyJointsLocateInfoFB btLocateInfo{ XR_TYPE_BODY_JOINTS_LOCATE_INFO_FB };
                    btLocateInfo.baseSpace = g_xrLocalSpace;
                    btLocateInfo.time = frameState.predictedDisplayTime;
                    if (XR_SUCCEEDED(g_xrLocateBodyJointsFB(g_xrBodyTracker, &btLocateInfo, &btLocations)) && btLocations.isActive) {
                        nextUb.active = true;
                        nextUb.hardwareTracked = true;
                        nextUb.confidence = btLocations.confidence;
                        const auto readJoint = [&](XrBodyJointFB j, bool& haveOut, float outPos[3]) {
                            if ((btJoints[j].locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0) {
                                outPos[0] = btJoints[j].pose.position.x;
                                outPos[1] = btJoints[j].pose.position.y;
                                outPos[2] = btJoints[j].pose.position.z;
                                VRBridge_ApplyDashboardStageComp(outPos, nullptr);
                                haveOut = true;
                            }
                        };
                        readJoint(XR_BODY_JOINT_NECK_FB, nextUb.haveNeck, nextUb.neckMeters);
                        readJoint(XR_BODY_JOINT_CHEST_FB, nextUb.haveChest, nextUb.chestMeters);
                        readJoint(XR_BODY_JOINT_HIPS_FB, nextUb.haveHips, nextUb.hipsMeters);
                        readJoint(XR_BODY_JOINT_LEFT_SHOULDER_FB, nextUb.haveClav[0], nextUb.clavMeters[0]);
                        readJoint(XR_BODY_JOINT_RIGHT_SHOULDER_FB, nextUb.haveClav[1], nextUb.clavMeters[1]);
                        readJoint(XR_BODY_JOINT_LEFT_ARM_UPPER_FB, nextUb.haveShoulder[0], nextUb.shoulderMeters[0]);
                        readJoint(XR_BODY_JOINT_RIGHT_ARM_UPPER_FB, nextUb.haveShoulder[1], nextUb.shoulderMeters[1]);
                        readJoint(XR_BODY_JOINT_LEFT_ARM_LOWER_FB, nextUb.haveElbow[0], nextUb.elbowMeters[0]);
                        readJoint(XR_BODY_JOINT_RIGHT_ARM_LOWER_FB, nextUb.haveElbow[1], nextUb.elbowMeters[1]);
                        readJoint(XR_BODY_JOINT_LEFT_HAND_WRIST_FB, nextUb.haveWrist[0], nextUb.wristMeters[0]);
                        readJoint(XR_BODY_JOINT_RIGHT_HAND_WRIST_FB, nextUb.haveWrist[1], nextUb.wristMeters[1]);
                    }
                }

                // OpenXR Vive Trackers (XR_HTCX_vive_tracker_interaction):
                // Works seamlessly across SteamLink, SteamVR (physical Vive Trackers), and Virtual Desktop ("Emulate Vive Trackers").
                {
                    auto readViveTracker = [&](XrTrackerRole role, bool& haveOut, float outPos[3],
                        bool* haveRotOut = nullptr, float outRot[9] = nullptr) {
                        XrHandPose tp = {};
                        if (XrInput_GetTrackerPose(role, tp)) {
                            outPos[0] = tp.posMeters[0];
                            outPos[1] = tp.posMeters[1];
                            outPos[2] = tp.posMeters[2];
                            haveOut = true;
                            if (haveRotOut && outRot) {
                                const float rLen = tp.rot[0] * tp.rot[0] + tp.rot[1] * tp.rot[1] + tp.rot[2] * tp.rot[2];
                                if (rLen > 0.5f) {
                                    std::memcpy(outRot, tp.rot, sizeof(float) * 9);
                                    *haveRotOut = true;
                                }
                            }
                            nextUb.active = true;
                            nextUb.hardwareTracked = true;
                            if (nextUb.confidence < 1.0f)
                                nextUb.confidence = 1.0f;
                        }
                    };
                    readViveTracker(kTrackerChest, nextUb.haveChest, nextUb.chestMeters);
                    readViveTracker(kTrackerWaist, nextUb.haveHips, nextUb.hipsMeters, &nextUb.haveHipsRot, nextUb.hipsRot);
                    readViveTracker(kTrackerLeftShoulder, nextUb.haveShoulder[0], nextUb.shoulderMeters[0]);
                    readViveTracker(kTrackerRightShoulder, nextUb.haveShoulder[1], nextUb.shoulderMeters[1]);
                    readViveTracker(kTrackerLeftElbow, nextUb.haveElbow[0], nextUb.elbowMeters[0]);
                    readViveTracker(kTrackerRightElbow, nextUb.haveElbow[1], nextUb.elbowMeters[1]);
                    readViveTracker(kTrackerLeftFoot, nextUb.haveFoot[0], nextUb.footMeters[0], nullptr, nextUb.footRot[0]);
                    readViveTracker(kTrackerRightFoot, nextUb.haveFoot[1], nextUb.footMeters[1], nullptr, nextUb.footRot[1]);
                    readViveTracker(kTrackerLeftKnee, nextUb.haveKnee[0], nextUb.kneeMeters[0]);
                    readViveTracker(kTrackerRightKnee, nextUb.haveKnee[1], nextUb.kneeMeters[1]);
                }

                // Synthesize / complete upper-body joints with Quest 3 inside-out biomechanical estimator:
                {
                    const int rightEyeIdx = (viewCount >= 2) ? 1 : 0;
                    const float headPos[3] = {
                        (eyePos[0][0] + eyePos[rightEyeIdx][0]) * 0.5f,
                        (eyePos[0][1] + eyePos[rightEyeIdx][1]) * 0.5f,
                        (eyePos[0][2] + eyePos[rightEyeIdx][2]) * 0.5f
                    };
                    const Mat3& headMat = eyeMat[0];
                    const float headRight[3] = { headMat.m[0], headMat.m[1], headMat.m[2] };
                    const float headUp[3] = { headMat.m[3], headMat.m[4], headMat.m[5] };
                    const float headFwd[3] = { headMat.m[6], headMat.m[7], headMat.m[8] };

                    const Mat3 yawRef = YawOnlyReference(headMat);
                    const float flatRight[3] = { yawRef.m[0], 0.0f, yawRef.m[2] };
                    const float flatUp[3] = { 0.0f, 1.0f, 0.0f };
                    const float flatFwd[3] = { yawRef.m[6], 0.0f, yawRef.m[8] };

                    nextUb.active = true;
                    if (!nextUb.haveNeck) {
                        // Cervical neck pivot (C7/T1): subtract rotated head offsets along headFwd/headUp
                        // so pitching up to look at the sky keeps the neck pivot stationary instead of
                        // sinking/pulling backward and inflating virtual hand reach.
                        for (int i = 0; i < 3; ++i)
                            nextUb.neckMeters[i] = headPos[i] - headFwd[i] * 0.09f - headUp[i] * 0.14f;
                        nextUb.haveNeck = true;
                    }
                    // Upright-equivalent head anchor relative to the stationary cervical neck pivot:
                    // reconstructs where eyes sit when head is level at the current body yaw.
                    for (int i = 0; i < 3; ++i)
                        nextUb.uprightHeadMeters[i] = nextUb.neckMeters[i] + flatFwd[i] * 0.09f + flatUp[i] * 0.14f;

                    // Estimate horizontal chest & waist orientation by fusing:
                    // 1) Hardware trackers (XR_FB_body_tracking or Vive Chest/Waist/Shoulder/Elbow trackers)
                    // 2) Quest 3 inside-out biomechanical estimator (shoulder-to-hand bearings + controller forward axes),
                    //    DECOUPLED from pure head turns within a +/-50 deg anatomical neck rotation zone!
                    static bool s_haveTorsoState = false;
                    static float s_torsoFwd[2] = { 0.0f, -1.0f };
                    static float s_waistFwd[2] = { 0.0f, -1.0f };
                    if (!s_haveTorsoState || !g_haveEyeReference[0]) {
                        s_torsoFwd[0] = flatFwd[0];
                        s_torsoFwd[1] = flatFwd[2];
                        s_waistFwd[0] = flatFwd[0];
                        s_waistFwd[1] = flatFwd[2];
                        s_haveTorsoState = true;
                    }
                    const float curRight[2] = { -s_torsoFwd[1], s_torsoFwd[0] };

                    XrHandPose hp[2] = {};
                    const bool haveHand[2] = { XrInput_GetHandPose(0, hp[0]), XrInput_GetHandPose(1, hp[1]) };
                    float wantFwdX = 0.0f, wantFwdZ = 0.0f;
                    bool haveTorsoCue = false;

                    // 1) Hardware shoulder / elbow / chest / waist trackers:
                    if (nextUb.hardwareTracked && nextUb.haveShoulder[0] && nextUb.haveShoulder[1]) {
                        const float sx = nextUb.shoulderMeters[1][0] - nextUb.shoulderMeters[0][0];
                        const float sz = nextUb.shoulderMeters[1][2] - nextUb.shoulderMeters[0][2];
                        const float sLen = std::sqrt(sx * sx + sz * sz);
                        if (sLen > 0.10f) {
                            const float tfx = sz / sLen, tfz = -sx / sLen;
                            wantFwdX += tfx * 2.5f;
                            wantFwdZ += tfz * 2.5f;
                            haveTorsoCue = true;
                        }
                    } else if (nextUb.hardwareTracked && nextUb.haveElbow[0] && nextUb.haveElbow[1]) {
                        const float ex = nextUb.elbowMeters[1][0] - nextUb.elbowMeters[0][0];
                        const float ez = nextUb.elbowMeters[1][2] - nextUb.elbowMeters[0][2];
                        const float eLen = std::sqrt(ex * ex + ez * ez);
                        if (eLen > 0.12f) {
                            const float tfx = ez / eLen, tfz = -ex / eLen;
                            if (tfx * s_torsoFwd[0] + tfz * s_torsoFwd[1] > 0.0f) {
                                wantFwdX += tfx * 1.5f;
                                wantFwdZ += tfz * 1.5f;
                                haveTorsoCue = true;
                            }
                        }
                    }
                    XrHandPose chestTp = {}, waistTp = {};
                    const bool haveChestTracker = XrInput_GetTrackerPose(kTrackerChest, chestTp);
                    const bool haveWaistTracker = XrInput_GetTrackerPose(kTrackerWaist, waistTp);
                    if (haveChestTracker) {
                        float tx = chestTp.rot[6], tz = chestTp.rot[8];
                        const float tLen = std::sqrt(tx * tx + tz * tz);
                        if (tLen > 0.1f) {
                            tx /= tLen; tz /= tLen;
                            if (tx * s_torsoFwd[0] + tz * s_torsoFwd[1] < 0.0f) { tx = -tx; tz = -tz; }
                            wantFwdX += tx * 3.0f;
                            wantFwdZ += tz * 3.0f;
                            haveTorsoCue = true;
                        }
                    }

                    // 2) Upper-body torso alignment:
                    // When dedicated hardware chest trackers are present, use their authoritative orientation.
                    // Without hardware trackers, maintain torso orientation independently from head turns (+/- 50 deg neck deadzone).
                    // Turning your head left/right within 50 deg does NOT rotate the torso, shoulders, or hands!
                    // If the head turns past 50 deg, the torso smoothly follows the excess turn.
                    // And hands never drag the torso, eliminating lateral deadzones completely.
                    if (!haveChestTracker) {
                        // Neck deadzone (20 deg): Head glances do NOT immediately rotate the chest,
                        // but deliberate head turns past 20 deg smoothly pull the chest along without sluggish delay.
                        // Controllers NEVER steer the chest, ensuring hands move 100% independently from the torso.
                        const float dotHT = std::clamp(flatFwd[0] * s_torsoFwd[0] + flatFwd[2] * s_torsoFwd[1], -1.0f, 1.0f);
                        const float crossHT = flatFwd[0] * s_torsoFwd[1] - flatFwd[2] * s_torsoFwd[0];
                        const float neckAngleRad = std::atan2(crossHT, dotHT);
                        constexpr float kMaxNeckRad = 20.0f * 3.1415926535f / 180.0f;
                        if (std::fabs(neckAngleRad) > kMaxNeckRad) {
                            const float excess = (neckAngleRad > 0.0f) ? (neckAngleRad - kMaxNeckRad) : (neckAngleRad + kMaxNeckRad);
                            const float ce = std::cos(excess), se = std::sin(excess);
                            const float nx = s_torsoFwd[0] * ce + s_torsoFwd[1] * se;
                            const float nz = -s_torsoFwd[0] * se + s_torsoFwd[1] * ce;
                            s_torsoFwd[0] = nx;
                            s_torsoFwd[1] = nz;
                        }
                    }

                    // 4) Waist / Hips forward:
                    if (haveWaistTracker) {
                        float wx = waistTp.rot[6], wz = waistTp.rot[8];
                        const float wLen = std::sqrt(wx * wx + wz * wz);
                        if (wLen > 0.1f) {
                            wx /= wLen; wz /= wLen;
                            if (wx * s_torsoFwd[0] + wz * s_torsoFwd[1] < 0.0f) { wx = -wx; wz = -wz; }
                            s_waistFwd[0] = wx;
                            s_waistFwd[1] = wz;
                        }
                    } else {
                        // Smoothly follow chest with a natural 15-deg waist-to-chest twist allowance:
                        s_waistFwd[0] += (s_torsoFwd[0] - s_waistFwd[0]) * 0.15f;
                        s_waistFwd[1] += (s_torsoFwd[1] - s_waistFwd[1]) * 0.15f;
                        const float wLen = std::sqrt(s_waistFwd[0] * s_waistFwd[0] + s_waistFwd[1] * s_waistFwd[1]);
                        if (wLen > 1e-4f) {
                            s_waistFwd[0] /= wLen;
                            s_waistFwd[1] /= wLen;
                        }
                        const float dotWT = std::clamp(s_torsoFwd[0] * s_waistFwd[0] + s_torsoFwd[1] * s_waistFwd[1], -1.0f, 1.0f);
                        const float crossWT = s_torsoFwd[0] * s_waistFwd[1] - s_torsoFwd[1] * s_waistFwd[0];
                        const float twistRad = std::atan2(crossWT, dotWT);
                        constexpr float kMaxTwistRad = 18.0f * 3.1415926535f / 180.0f;
                        if (std::fabs(twistRad) > kMaxTwistRad) {
                            const float ex = (twistRad > 0.0f) ? (twistRad - kMaxTwistRad) : (twistRad + kMaxTwistRad);
                            const float ce = std::cos(ex), se = std::sin(ex);
                            const float nx = s_waistFwd[0] * ce + s_waistFwd[1] * se;
                            const float nz = -s_waistFwd[0] * se + s_waistFwd[1] * ce;
                            s_waistFwd[0] = nx;
                            s_waistFwd[1] = nz;
                        }
                    }

                    nextUb.chestForward[0] = s_torsoFwd[0];
                    nextUb.chestForward[1] = 0.0f;
                    nextUb.chestForward[2] = s_torsoFwd[1];
                    nextUb.chestRight[0] = -nextUb.chestForward[2];
                    nextUb.chestRight[1] = 0.0f;
                    nextUb.chestRight[2] = nextUb.chestForward[0];

                    if (g_haveEyeReference[0]) {
                        const Mat3& ref = g_eyeReference[0];
                        const float tRight = nextUb.chestForward[0] * ref.m[0] + nextUb.chestForward[2] * ref.m[2];
                        const float tFwd = nextUb.chestForward[0] * ref.m[6] + nextUb.chestForward[2] * ref.m[8];
                        nextUb.torsoYawDeg = std::atan2(tRight, tFwd) * (180.0f / 3.1415926535f);

                        const float wRight = s_waistFwd[0] * ref.m[0] + s_waistFwd[1] * ref.m[2];
                        const float wFwd = s_waistFwd[0] * ref.m[6] + s_waistFwd[1] * ref.m[8];
                        nextUb.waistYawDeg = std::atan2(wRight, wFwd) * (180.0f / 3.1415926535f);
                    }

                    if (!nextUb.haveChest) {
                        for (int i = 0; i < 3; ++i)
                            nextUb.chestMeters[i] = nextUb.neckMeters[i] - flatUp[i] * 0.16f - nextUb.chestForward[i] * 0.02f;
                        nextUb.haveChest = true;
                    }
                    if (!nextUb.haveHips) {
                        // Inside-out pelvis/waist estimation: slightly behind chest along chestForward so leaning
                        // the head/chest hinges from a stable anatomical waist below the chest:
                        for (int i = 0; i < 3; ++i)
                            nextUb.hipsMeters[i] = nextUb.chestMeters[i] - flatUp[i] * 0.36f - nextUb.chestForward[i] * 0.02f;
                        nextUb.haveHips = true;
                    }

                    for (int h = 0; h < 2; ++h) {
                        const float sideSign = (h == 0) ? -1.0f : 1.0f;
                        if (!nextUb.haveClav[h]) {
                            for (int i = 0; i < 3; ++i) {
                                nextUb.clavMeters[h][i] = nextUb.neckMeters[i]
                                    + nextUb.chestRight[i] * (sideSign * 0.045f)
                                    - flatUp[i] * 0.05f
                                    + nextUb.chestForward[i] * 0.02f;
                            }
                            nextUb.haveClav[h] = true;
                        }
                        if (!nextUb.haveShoulder[h]) {
                            float baseShoulder[3];
                            for (int i = 0; i < 3; ++i) {
                                baseShoulder[i] = nextUb.neckMeters[i]
                                    + nextUb.chestRight[i] * (sideSign * 0.185f)
                                    - flatUp[i] * 0.07f
                                    + nextUb.chestForward[i] * 0.01f;
                            }
                            if (nextUb.haveElbow[h]) {
                                // When an Elbow Vive Tracker is active without a dedicated Shoulder Tracker,
                                // drive scapular protraction & shrug directly from the tracked upper-arm vector:
                                float toElbow[3] = {
                                    nextUb.elbowMeters[h][0] - baseShoulder[0],
                                    nextUb.elbowMeters[h][1] - baseShoulder[1],
                                    nextUb.elbowMeters[h][2] - baseShoulder[2]
                                };
                                const float dist = std::sqrt(toElbow[0] * toElbow[0] + toElbow[1] * toElbow[1] + toElbow[2] * toElbow[2]);
                                if (dist > 0.15f) {
                                    const float protract = (std::min)((dist - 0.15f) * 0.18f, 0.045f) / dist;
                                    baseShoulder[0] += toElbow[0] * protract;
                                    baseShoulder[1] += toElbow[1] * protract * 0.70f;
                                    baseShoulder[2] += toElbow[2] * protract;
                                }
                            } else if (haveHand[h]) {
                                // Scapular protraction & elevation when reaching:
                                float toHand[3] = {
                                    hp[h].posMeters[0] - baseShoulder[0],
                                    hp[h].posMeters[1] - baseShoulder[1],
                                    hp[h].posMeters[2] - baseShoulder[2]
                                };
                                const float dist = std::sqrt(toHand[0] * toHand[0] + toHand[1] * toHand[1] + toHand[2] * toHand[2]);
                                if (dist > 0.25f) {
                                    const float protract = (std::min)((dist - 0.25f) * 0.10f, 0.045f) / dist;
                                    baseShoulder[0] += toHand[0] * protract;
                                    baseShoulder[1] += toHand[1] * protract * 0.65f;
                                    baseShoulder[2] += toHand[2] * protract;
                                }
                            }
                            std::memcpy(nextUb.shoulderMeters[h], baseShoulder, sizeof(baseShoulder));
                            nextUb.haveShoulder[h] = true;
                        }
                        if (!nextUb.haveWrist[h] && haveHand[h]) {
                            std::memcpy(nextUb.wristMeters[h], hp[h].posMeters, sizeof(hp[h].posMeters));
                            nextUb.haveWrist[h] = true;
                        }
                        if (!nextUb.haveElbow[h] && haveHand[h] && nextUb.haveShoulder[h]) {
                            const float* S = nextUb.shoulderMeters[h];
                            const float* W = hp[h].posMeters;
                            float sw[3] = { W[0] - S[0], W[1] - S[1], W[2] - S[2] };
                            const float swLen = std::sqrt(sw[0] * sw[0] + sw[1] * sw[1] + sw[2] * sw[2]);
                            if (swLen > 0.04f) {
                                const float dir[3] = { sw[0] / swLen, sw[1] / swLen, sw[2] / swLen };
                                constexpr float kL1 = 0.30f;
                                constexpr float kL2 = 0.28f;
                                const float d = (std::min)((std::max)(swLen, 0.06f), kL1 + kL2 - 0.005f);
                                const float a = (kL1 * kL1 - kL2 * kL2 + d * d) / (2.0f * d);
                                const float hSq = (std::max)(0.0f, kL1 * kL1 - a * a);
                                const float hHeight = std::sqrt(hSq);

                                // Controller orientation cues for natural inside-out elbow flare:
                                const float ctrlRight[3] = { hp[h].rot[0], hp[h].rot[1], hp[h].rot[2] };
                                const float ctrlUp[3] = { hp[h].rot[3], hp[h].rot[4], hp[h].rot[5] };
                                float pole[3] = {
                                    -flatUp[0] + nextUb.chestRight[0] * (sideSign * 0.42f) - nextUb.chestForward[0] * 0.25f
                                        - ctrlUp[0] * 0.30f + ctrlRight[0] * (sideSign * 0.20f),
                                    -flatUp[1] + nextUb.chestRight[1] * (sideSign * 0.42f) - nextUb.chestForward[1] * 0.25f
                                        - ctrlUp[1] * 0.30f + ctrlRight[1] * (sideSign * 0.20f),
                                    -flatUp[2] + nextUb.chestRight[2] * (sideSign * 0.42f) - nextUb.chestForward[2] * 0.25f
                                        - ctrlUp[2] * 0.30f + ctrlRight[2] * (sideSign * 0.20f)
                                };
                                const float along = pole[0] * dir[0] + pole[1] * dir[1] + pole[2] * dir[2];
                                float perp[3] = { pole[0] - dir[0] * along, pole[1] - dir[1] * along, pole[2] - dir[2] * along };
                                const float pLen = std::sqrt(perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2]);
                                if (pLen > 1e-4f) {
                                    perp[0] /= pLen; perp[1] /= pLen; perp[2] /= pLen;
                                } else {
                                    perp[0] = nextUb.chestRight[0] * sideSign;
                                    perp[1] = -0.7f;
                                    perp[2] = nextUb.chestRight[2] * sideSign;
                                }
                                for (int i = 0; i < 3; ++i)
                                    nextUb.elbowMeters[h][i] = S[i] + dir[i] * a + perp[i] * hHeight;
                                nextUb.haveElbow[h] = true;
                            }
                        }
                    }
                }

                XRBridgeHandSnapshot nextHands[2] = {};
                for (int h = 0; h < 2; ++h) {
                    XrHandPose hpSnap = {};
                    if (XrInput_GetHandPose(h, hpSnap)) {
                        nextHands[h].valid = true;
                        std::memcpy(nextHands[h].posMeters, hpSnap.posMeters, sizeof(nextHands[h].posMeters));
                        std::memcpy(nextHands[h].rot, hpSnap.rot, sizeof(nextHands[h].rot));
                    }
                }

                AcquireSRWLockExclusive(&g_eyeViewsLock);
                std::memcpy(g_eyeViews, next, sizeof(g_eyeViews));
                std::memcpy(g_eyeViewHands, nextHands, sizeof(g_eyeViewHands));
                g_upperBodyPose = nextUb;
                g_eyeViewsPoseId = poseId;
                g_haveEyeViews = true;
                // The frame the deltas are measured against, published with
                // them. Up must be strictly gravity-aligned (0, 1, 0) so that
                // turning or pitching the head can never tilt or shift the physical floor.
                if (g_haveEyeReference[kEyeLeft]) {
                    const float* m = g_eyeReference[kEyeLeft].m;
                    float fwdX = m[6], fwdZ = m[8];
                    float fwdLen = std::sqrt(fwdX * fwdX + fwdZ * fwdZ);
                    if (fwdLen < 1e-4f) {
                        fwdX = 0.0f; fwdZ = -1.0f; fwdLen = 1.0f;
                    }
                    fwdX /= fwdLen;
                    fwdZ /= fwdLen;
                    // In OpenXR: +X right, +Y up, -Z forward.
                    // Right vector perpendicular to horizontal forward:
                    const float rgtX = -fwdZ;
                    const float rgtZ = fwdX;
                    g_trackingFrame[0] = rgtX; g_trackingFrame[1] = 0.0f; g_trackingFrame[2] = rgtZ;
                    g_trackingFrame[3] = 0.0f; g_trackingFrame[4] = 1.0f; g_trackingFrame[5] = 0.0f;
                    g_trackingFrame[6] = fwdX; g_trackingFrame[7] = 0.0f; g_trackingFrame[8] = fwdZ;
                    g_haveTrackingFrame = true;
                }
                ReleaseSRWLockExclusive(&g_eyeViewsLock);
                if (recenteredThisFrame) {
                    StereoTest_RecentreLean();
                    CameraRigHook_RecenterRoomscale();
                    StereoTest_RecenterTheatre();
                    Log_Printf("XRBridge: recentering - forward is now wherever the headset faces (yaw only)");
                }
                g_currentPoseId.store(poseId, std::memory_order_release);
                SignalXrFrameTick(true);
            }

            // Read whichever slot the producer most recently published as
            // front - never the slot it might currently be writing into
            // (see g_eyeFrontIndex's comment). Track generation per eye to
            // detect and count resubmitting the same image again, matching
            // fear-vr's own reusedFrames_ diagnostic (their docs: this is
            // NOT an error, it's expected whenever the XR compositor's own
            // cadence outruns how often the game produces a genuinely new
            // frame - see project memory on their TESTING.md numbers).
            const int leftFrontSlot = g_eyeFrontIndex[kEyeLeft].load(std::memory_order_acquire);
            const int rightFrontSlot = g_eyeFrontIndex[kEyeRight].load(std::memory_order_acquire);
            ID3D11Texture2D* srcTex[2] = { g_d3d11LeftTex[leftFrontSlot], g_d3d11RightTex[rightFrontSlot] };

            // Which pose were these pixels actually drawn with? Submitting
            // the freshly-located pose instead is what made the image lurch
            // on every head movement (see openxr_bridge.h). Fall back to the
            // fresh pose only when the tag is missing or has already been
            // overwritten in the ring - i.e. the game is more than
            // kPoseRingSize frames behind, at which point nothing is going
            // to look good anyway.
            XrPosef submitPose[2] = { views[0].pose, views[1].pose };
            XrFovf submitFov[2] = { views[0].fov, views[1].fov };
            // Skipped entirely in direct-submit mode: nothing tags the eye
            // slots there, so this lookup would miss on every single frame and
            // did - it was counting one phantom "fallback" per real hit and
            // made the tagging look 50% broken when it was fine.
            const bool stagedTagging = !g_directAddonSubmit.load(std::memory_order_relaxed);
            const XRBridgePoseId taggedId =
                stagedTagging ? g_slotPoseId[leftFrontSlot].load(std::memory_order_acquire) : 0;
            if (stagedTagging) {
            if (taggedId != 0) {
                const RenderedPose& entry = g_poseRing[taggedId % kPoseRingSize];
                if (entry.id.load(std::memory_order_acquire) == taggedId) {
                    for (int eye = 0; eye < 2; ++eye) {
                        submitPose[eye] = entry.pose[eye];
                        submitFov[eye] = entry.fov[eye];
                    }
                    // End-to-end age: how long ago the pose this image was
                    // rendered with was located. That is the delay the user
                    // sees as the headset trailing the desktop mirror, and it
                    // is the number to beat if we start removing pipeline
                    // hops (addon slot -> eye texture -> swapchain).
                    const double nowMsSubmit = NowMillis();
                    const double ageMs = nowMsSubmit - entry.publishedMs;
                    NoteAgeSplit(entry, nowMsSubmit);
                    if (ageMs >= 0.0 && ageMs < 1000.0) {
                        g_frameAgeSumMs += ageMs;
                        ++g_frameAgeCount;
                        if (ageMs > g_frameAgeWorstMs)
                            g_frameAgeWorstMs = ageMs;
                    }
                    g_poseHits.fetch_add(1, std::memory_order_relaxed);
                } else {
                    g_poseMisses.fetch_add(1, std::memory_order_relaxed);
                }
            } else {
                g_poseMisses.fetch_add(1, std::memory_order_relaxed);
            }
            } // stagedTagging
            const UINT64 curGeneration[2] = { g_eyeGeneration[kEyeLeft].load(std::memory_order_acquire), g_eyeGeneration[kEyeRight].load(std::memory_order_acquire) };
            static UINT64 s_lastSubmittedGeneration[2] = { 0, 0 };
            static UINT64 s_reusedFrameCount[2] = { 0, 0 };
            static UINT64 s_submittedFrameCount[2] = { 0, 0 };
            const char* eyeNames[2] = { "left", "right" };

            // ---- Direct submit: addon frame straight into the swapchain ----
            // Both images have to be held at once, because the addon crops
            // the left and right halves of one source in a single locked
            // read, so this cannot use the per-eye loop below.
            const bool directSubmit = g_usingD3D12AddonPath && haveViews &&
                g_directAddonSubmit.load(std::memory_order_relaxed);
            if (directSubmit) {
                uint32_t imageIndex[2] = { 0, 0 };
                bool acquired[2] = { false, false };
                const int eyes = static_cast<int>(viewCount) < 2 ? static_cast<int>(viewCount) : 2;

                for (int eye = 0; eye < eyes; ++eye) {
                    XrSwapchainImageAcquireInfo acquireInfo{ XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO };
                    if (XR_FAILED(xrAcquireSwapchainImage(g_xrSwapchain[eye], &acquireInfo, &imageIndex[eye])))
                        continue;
                    XrSwapchainImageWaitInfo waitImgInfo{ XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO };
                    waitImgInfo.timeout = XR_INFINITE_DURATION;
                    acquired[eye] = XR_SUCCEEDED(xrWaitSwapchainImage(g_xrSwapchain[eye], &waitImgInfo));
                }

                if (acquired[0] && acquired[1]) {
                    static uint32_t s_lastCopiedIdx[2] = { 0, 0 };
                    static bool s_haveLastCopied = false;
                    static XrSwapchain s_lastSwapchainHandle = XR_NULL_HANDLE;
                    if (g_xrSwapchain[0] != s_lastSwapchainHandle) {
                        s_lastSwapchainHandle = g_xrSwapchain[0];
                        s_haveLastCopied = false;
                    }

                    int addonSlot = -1;
                    uint64_t addonPose = 0;
                    bool copied = false;
                    ScopedTimer t("DirectSubmitCopy", logThisIteration);
                    StallWatch sw("copying the game frame into the headset images");
                    // A bounded wait, not a skip: on this thread a skip costs
                    // a whole displayed frame (that is what made the first
                    // direct-submit attempt slower than the staged path), so
                    // spending up to 5 ms waiting for the GPU is the cheaper
                    // trade by a wide margin.
                    if (D3D12AddonBridge_CopyToEyeSlots(g_d3d11Context,
                            g_xrSwapchainImages[kEyeLeft][imageIndex[kEyeLeft]].texture,
                            g_xrSwapchainImages[kEyeRight][imageIndex[kEyeRight]].texture,
                            g_eyeWidth, g_eyeHeight, &addonSlot, kDirectSubmitWaitMs, &copied, &addonPose)
                        && addonSlot >= 0 && copied) {
                        s_lastCopiedIdx[0] = imageIndex[0];
                        s_lastCopiedIdx[1] = imageIndex[1];
                        s_haveLastCopied = true;
                        // Pose the game rendered THIS addon frame with.
                        const XRBridgePoseId tagged = (addonPose != 0) ? addonPose :
                            g_addonSlotPoseId[addonSlot].load(std::memory_order_acquire);
                        bool tagValid = false;
                        if (tagged != 0) {
                            const RenderedPose& entry = g_poseRing[tagged % kPoseRingSize];
                            if (entry.id.load(std::memory_order_acquire) == tagged) {
                                tagValid = true;
                                for (int eye = 0; eye < 2; ++eye) {
                                    submitPose[eye] = entry.pose[eye];
                                    submitFov[eye] = entry.fov[eye];
                                    s_lastGoodSubmitPose[eye] = submitPose[eye];
                                    s_lastGoodSubmitFov[eye] = submitFov[eye];
                                }
                                s_haveLastGoodSubmitPose = true;
                                const double nowMsSubmit = NowMillis();
                                const double ageMs = nowMsSubmit - entry.publishedMs;
                                NoteAgeSplit(entry, nowMsSubmit);
                                if (ageMs >= 0.0 && ageMs < 1000.0) {
                                    g_frameAgeSumMs += ageMs;
                                    ++g_frameAgeCount;
                                    if (ageMs > g_frameAgeWorstMs)
                                        g_frameAgeWorstMs = ageMs;
                                }
                                ++g_poseHits;
                                // Remember what this swapchain image now
                                // holds, so a later frame that fails to copy
                                // can still describe it honestly.
                                for (int eye = 0; eye < 2; ++eye)
                                    g_imagePoseId[eye][imageIndex[eye] % kMaxSwapchainImages] = tagged;
                            }
                        }
                        if (!tagValid) {
                            ++g_poseMisses;
                            if (s_haveLastGoodSubmitPose) {
                                for (int eye = 0; eye < 2; ++eye) {
                                    submitPose[eye] = s_lastGoodSubmitPose[eye];
                                    submitFov[eye] = s_lastGoodSubmitFov[eye];
                                }
                            }
                        }
                    } else {
                        // Nothing was written by the addon bridge this tick. Copy
                        // the most recent complete swapchain image into the newly
                        // acquired slot so the compositor never shows an unwritten
                        // or cleared swapchain texture, and keep the matching pose.
                        if (s_haveLastCopied && g_d3d11Context) {
                            for (int eye = 0; eye < 2; ++eye) {
                                if (imageIndex[eye] != s_lastCopiedIdx[eye]
                                    && s_lastCopiedIdx[eye] < g_xrSwapchainImages[eye].size()
                                    && imageIndex[eye] < g_xrSwapchainImages[eye].size()) {
                                    g_d3d11Context->CopyResource(
                                        g_xrSwapchainImages[eye][imageIndex[eye]].texture,
                                        g_xrSwapchainImages[eye][s_lastCopiedIdx[eye]].texture);
                                    g_imagePoseId[eye][imageIndex[eye] % kMaxSwapchainImages] =
                                        g_imagePoseId[eye][s_lastCopiedIdx[eye] % kMaxSwapchainImages];
                                }
                            }
                            g_d3d11Context->Flush();
                        }
                        bool heldValid = false;
                        for (int eye = 0; eye < 2; ++eye) {
                            const XRBridgePoseId held = g_imagePoseId[eye][imageIndex[eye] % kMaxSwapchainImages];
                            if (held == 0)
                                continue;
                            const RenderedPose& e = g_poseRing[held % kPoseRingSize];
                            if (e.id.load(std::memory_order_acquire) == held) {
                                submitPose[eye] = e.pose[eye];
                                submitFov[eye] = e.fov[eye];
                                heldValid = true;
                            }
                        }
                        if (!heldValid && s_haveLastGoodSubmitPose) {
                            for (int eye = 0; eye < 2; ++eye) {
                                submitPose[eye] = s_lastGoodSubmitPose[eye];
                                submitFov[eye] = s_lastGoodSubmitFov[eye];
                            }
                        }
                        ++g_poseMisses;
                    }
                }

                for (int eye = 0; eye < eyes; ++eye) {
                    if (!acquired[eye])
                        continue;
                    XrSwapchainImageReleaseInfo releaseInfo{ XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
                    xrReleaseSwapchainImage(g_xrSwapchain[eye], &releaseInfo);
                    projViews[eye].type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
                    projViews[eye].pose = submitPose[eye];
                    projViews[eye].fov = submitFov[eye];
                    projViews[eye].subImage.swapchain = g_xrSwapchain[eye];
                    projViews[eye].subImage.imageRect.offset = { 0, 0 };
                    projViews[eye].subImage.imageRect.extent = { static_cast<int32_t>(g_eyeWidth),
                        static_cast<int32_t>(g_eyeHeight) };
                }
            }

            for (int eye = 0; !directSubmit && eye < static_cast<int>(viewCount) && haveViews && srcTex[eye]; ++eye) {
                ++s_submittedFrameCount[eye];
                if (curGeneration[eye] != 0 && curGeneration[eye] == s_lastSubmittedGeneration[eye])
                    ++s_reusedFrameCount[eye];
                s_lastSubmittedGeneration[eye] = curGeneration[eye];
                // Tell the producer this frame has been taken - see
                // ShouldCopyThisCall. Until it changes, the game thread has
                // no reason to touch the shared D3D11 context again.
                g_eyeConsumedGeneration[eye].store(curGeneration[eye], std::memory_order_release);
                if (logThisIteration) {
                    Log_Printf("XRBridge: eye %d reused=%llu/%llu submitted frames", eye,
                        s_reusedFrameCount[eye], s_submittedFrameCount[eye]);
                }
                char label[64];
                XrSwapchainImageAcquireInfo acquireInfo{ XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO };
                uint32_t imageIndex = 0;
                XrResult acquireResult;
                {
                    _snprintf_s(label, sizeof(label), _TRUNCATE, "xrAcquireSwapchainImage(%s)", eyeNames[eye]);
                    ScopedTimer t(label, logThisIteration);
                    acquireResult = xrAcquireSwapchainImage(g_xrSwapchain[eye], &acquireInfo, &imageIndex);
                }
                if (XR_FAILED(acquireResult))
                    continue;
                XrSwapchainImageWaitInfo waitImgInfo{ XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO };
                waitImgInfo.timeout = XR_INFINITE_DURATION;
                XrResult waitResult;
                {
                    _snprintf_s(label, sizeof(label), _TRUNCATE, "xrWaitSwapchainImage(%s)", eyeNames[eye]);
                    ScopedTimer t(label, logThisIteration);
                    waitResult = xrWaitSwapchainImage(g_xrSwapchain[eye], &waitImgInfo);
                }
                if (XR_SUCCEEDED(waitResult)) {
                    if (placeholderMode) {
                        // Diagnostic placeholder path (see
                        // kDiagnosticPlaceholderMode) - skip the real
                        // cross-API copy entirely and just clear the
                        // swapchain image to a solid color, so this frame's
                        // "workload" is as close to zero as a real
                        // layerCount=1 submission can be.
                        _snprintf_s(label, sizeof(label), _TRUNCATE, "ClearPlaceholder(%s)", eyeNames[eye]);
                        ScopedTimer t(label, logThisIteration);
                        ID3D11RenderTargetView* placeholderRtv = nullptr;
                        if (SUCCEEDED(g_d3d11Device->CreateRenderTargetView(
                                g_xrSwapchainImages[eye][imageIndex].texture, nullptr, &placeholderRtv))) {
                            const float kPlaceholderColor[4] = { 0.0f, 0.4f, 1.0f, 1.0f };
                            g_d3d11Context->ClearRenderTargetView(placeholderRtv, kPlaceholderColor);
                            placeholderRtv->Release();
                        }
                    } else {
                        _snprintf_s(label, sizeof(label), _TRUNCATE, "CopyResource(%s)", eyeNames[eye]);
                        ScopedTimer t(label, logThisIteration);
                        // CopySubresourceRegion (not CopyResource, which requires
                        // identical src/dst dimensions) - the swapchain image may
                        // now be allocated larger than our content texture (see
                        // CreateXrSessionAndSwapchains), so this places our full
                        // g_eyeWidth x g_eyeHeight content in the swapchain's
                        // top-left corner, matching the composition layer's
                        // imageRect below.
                        D3D11_BOX srcBox{ 0, 0, 0, g_eyeWidth, g_eyeHeight, 1 };
                        g_d3d11Context->CopySubresourceRegion(g_xrSwapchainImages[eye][imageIndex].texture, 0, 0, 0, 0,
                            srcTex[eye], 0, &srcBox);
                    }
                }
                XrSwapchainImageReleaseInfo releaseInfo{ XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
                {
                    _snprintf_s(label, sizeof(label), _TRUNCATE, "xrReleaseSwapchainImage(%s)", eyeNames[eye]);
                    ScopedTimer t(label, logThisIteration);
                    xrReleaseSwapchainImage(g_xrSwapchain[eye], &releaseInfo);
                }

                projViews[eye].type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
                projViews[eye].pose = submitPose[eye];
                projViews[eye].fov = submitFov[eye];
                projViews[eye].subImage.swapchain = g_xrSwapchain[eye];
                projViews[eye].subImage.imageRect.offset = { 0, 0 };
                projViews[eye].subImage.imageRect.extent = { static_cast<int32_t>(g_eyeWidth), static_cast<int32_t>(g_eyeHeight) };
            }
        }

        XrCompositionLayerProjection projLayer{ XR_TYPE_COMPOSITION_LAYER_PROJECTION };
        projLayer.space = g_xrLocalSpace;
        projLayer.viewCount = viewCount;
        projLayer.views = projViews;
        const XrCompositionLayerBaseHeader* layers[1] = { reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projLayer) };

        if (!syncedInputThisFrame)
            XrInput_Sync(g_xrSession, g_xrLocalSpace, frameState.predictedDisplayTime);

        XrFrameEndInfo endInfo{ XR_TYPE_FRAME_END_INFO };
        endInfo.displayTime = frameState.predictedDisplayTime;
        endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        // No layer while VR is off: the runtime shows its own empty scene
        // instead of our last frame.
        endInfo.layerCount = (frameState.shouldRender && haveViews && g_xrOutputOn.load(std::memory_order_acquire)) ? 1 : 0;
        endInfo.layers = layers;
        {
            ScopedTimer t("xrEndFrame", logThisIteration);
            StallWatch sw("handing the frame to the runtime");
            r = xrEndFrame(g_xrSession, &endInfo);
        }
        static UINT64 g_frameCount = 0;
        ++g_frameCount;
        // Every five seconds rather than every 600 frames (2026-09-16): a
        // short session never reached 600 and left no trace at all, which is
        // exactly when someone reports judder and asks what the numbers were.
        //
        // Judder while turning, none while sitting still, says the picture is
        // not being reprojected onto your head properly. These four readings
        // tell apart the three causes people keep proposing:
        //  * "fell back" climbing means the pose tag isn't reaching the
        //    submit thread, so a pose the image was never drawn with is going
        //    to the compositor, and every head turn under-corrects;
        //  * image age, especially the worst, says how stale the pixels are;
        //  * the game's own rate against the headset's says whether it is
        //    simply running slower than the display, which judders the WORLD
        //    while sitting still rather than the view while turning;
        //  * reused frames say how often the same image was shown twice.
        static ULONGLONG s_statsMs = 0;
        const ULONGLONG statsNow = GetTickCount64();
        if (!s_statsMs)
            s_statsMs = statsNow;
        if (statsNow - s_statsMs >= 5000) {
            const unsigned long long ageCount = g_frameAgeCount;
            const double ageSum = g_frameAgeSumMs;
            if (ageCount)
                g_statusImageAgeMs.store(static_cast<float>(ageSum / static_cast<double>(ageCount)), std::memory_order_relaxed);
            const double ageWorst = g_frameAgeWorstMs;
            g_frameAgeCount = 0;
            g_frameAgeSumMs = 0.0;
            g_frameAgeWorstMs = 0.0;

            const unsigned long long presented = g_framesPresented.exchange(0, std::memory_order_relaxed);
            const float gameHz = static_cast<float>(presented) * 1000.0f / static_cast<float>(statsNow - s_statsMs);
            const float periodMs = g_statusPredictedPeriodMs.load(std::memory_order_relaxed);
            s_statsMs = statsNow;

            const unsigned long long splitCount = g_ageSplitCount;
            const double gameAvg = splitCount ? g_ageGameSumMs / static_cast<double>(splitCount) : 0.0;
            const double pipeAvg = splitCount ? g_agePipeSumMs / static_cast<double>(splitCount) : 0.0;
            const double gameWorst = g_ageGameWorstMs, pipeWorst = g_agePipeWorstMs;
            g_ageGameSumMs = g_agePipeSumMs = g_ageGameWorstMs = g_agePipeWorstMs = 0.0;
            g_ageSplitCount = 0;

            // Developer only (2026-09-18). This is a synchronous disk write, with
            // a mutex and an fflush, on the thread that paces xrWaitFrame and
            // xrEndFrame - once a second, every second, in a shipped build. Stall
            // that thread and a submit is missed, which is a dropped frame on a
            // perfect beat. A tester measured a rock-solid 120 going to 100 and
            // back, and it happened sitting on the menu.
#if RE5VR_DIAGNOSTICS
            Log_Printf("XRBridge pacing: game %.0f fps, we submit %.0f/s, headset %.0f Hz | image age avg %.1f ms, "
                       "worst %.1f ms | of that: the game took %.1f ms (worst %.1f), our path took %.1f ms (worst "
                       "%.1f) | pose from the rendered frame %llu, fell back %llu",
                gameHz, g_statusSubmitHz.load(std::memory_order_relaxed), periodMs > 0.0f ? 1000.0f / periodMs : 0.0f,
                ageCount ? ageSum / static_cast<double>(ageCount) : 0.0, ageWorst, gameAvg, gameWorst, pipeAvg,
                pipeWorst, g_poseHits.exchange(0, std::memory_order_relaxed),
                g_poseMisses.exchange(0, std::memory_order_relaxed));
#else
            (void)gameHz;
            (void)periodMs;
            (void)ageWorst;
            (void)gameAvg;
            (void)pipeAvg;
            (void)gameWorst;
            (void)pipeWorst;
            (void)ageSum;
            (void)ageCount;
            g_poseHits.exchange(0, std::memory_order_relaxed);
            g_poseMisses.exchange(0, std::memory_order_relaxed);
#endif

            // Is the runtime pacing us at the rate the headset agreed to? A
            // cadence well under it means the runtime has taken the session to
            // half rate and is filling in the gaps itself. Measured, not
            // guessed, because no extension reports it: the user's 90 Hz Quest
            // handed us 45 with spacewarp on and 90 with it off, same hardware,
            // same build (2026-09-17). Only flipped after a full window, so a
            // loading screen can't trip it.
            const float wantHz = g_requestedRefreshHz.load(std::memory_order_relaxed);
            const float gotHz = periodMs > 0.0f ? 1000.0f / periodMs : 0.0f;
            if (wantHz > 0.0f && gotHz > 0.0f) {
                const bool halving = gotHz < wantHz * 0.75f;
                if (halving != g_runtimeHalvingUs.exchange(halving, std::memory_order_relaxed)) {
                    if (halving) {
                        Log_Printf("XRBridge: the headset agreed to %.0f Hz but the runtime is pacing us at %.0f Hz. "
                                   "It has taken the session to a lower rate and is inventing the frames in between. "
                                   "We already submit at the headset's own rate, so those invented frames replace real "
                                   "ones and can only guess at head movement - this is what makes turning your head "
                                   "judder. Turn Synchronous Spacewarp (Virtual Desktop) or ASW/motion smoothing off.",
                            wantHz, gotHz);
                    } else {
                        Log_Printf("XRBridge: the runtime is pacing us at %.0f Hz again, matching the %.0f Hz the "
                                   "headset agreed to - every frame you see is one we drew.",
                            gotHz, wantHz);
                    }
                }
            }
        }
        if (XR_FAILED(r)) {
            Log_Printf("XRBridge: xrEndFrame failed (count=%llu) -> %s", g_frameCount, XrResultName(r));
        } else {
            if (!g_xrPoseLocked) {
                g_xrPoseLocked = true;
                Log_Printf("XRBridge: pose locked (first successful xrEndFrame, count=%llu)", g_frameCount);
            }
            ++g_framesSincePoseLock;
            if (g_framesSincePoseLock == kPoseSettleFrames) {
                Log_Printf("XRBridge: pose settled (%d frames since lock) - orientation reference capture now allowed", g_framesSincePoseLock);
            }
        }
        if (XR_SUCCEEDED(r) && g_frameCount % 300 == 0) {
            Log_Printf("XRBridge: frame heartbeat count=%llu", g_frameCount);
        }
}

// 2026-07-29: runs XrSubmitOneFrame in a continuous loop on its own
// thread, decoupled from the game's own EndScene cadence - see
// XrSubmitOneFrame's comment for why this replaced the synchronous
// call-from-EndScene design. xrWaitFrame's own block naturally paces this
// loop once the session is running; the only case that needs an explicit
// guard is the brief pre-session window, where every call would otherwise
// return near-instantly (PumpXrEvents with nothing to do yet) and spin a
// core at 100%.
bool StepSessionTeardown();

DWORD WINAPI XrSubmitThreadProc(LPVOID)
{
    while (!g_submitExit.load(std::memory_order_acquire)) {
        // Parked between frames while the render thread rebuilds the
        // swapchains (RebuildEyeSwapchains) - never inside one.
        // Cleared before the check, so "paused" can only ever be seen while
        // this thread is really between frames.
        g_submitPaused.store(false, std::memory_order_release);
        if (g_submitPauseRequest.load(std::memory_order_acquire)) {
            g_submitPaused.store(true, std::memory_order_release);
            Sleep(1);
            continue;
        }
        if (g_sessionTeardownRequest.load(std::memory_order_acquire) && StepSessionTeardown()) {
            Sleep(5);
            continue;
        }
        // Never touch g_xrInstance / xrPollEvent while no session exists (prevents
        // a fatal race inside SteamVR's vrclient.dll when recreating a session
        // after switching back from Flat Vanilla).
        if (!g_xrSessionReady.load(std::memory_order_acquire)) {
            Sleep(5);
            continue;
        }
        XrSubmitOneFrame();
        if (!g_xrSessionRunning)
            Sleep(5);
    }
    return 0;
}

// ---- Rebuilding the swapchains (2026-09-14) -----------------------------
// Full resolution per eye takes its size from the runtime each time VR is
// switched on, so the eye size can differ from the one the session was built
// with (the player changed SteamVR's or Virtual Desktop's resolution, or
// turned the feature off). The session stays; only the two swapchains - and
// the staged path's eye textures - are replaced, with the submit thread
// parked between frames. Addon path only: the D3D9 readback path's surfaces
// are sized once and it is a fallback nobody runs.
bool RebuildEyeSwapchains(UINT eyeWidth, UINT eyeHeight)
{
    g_submitPauseRequest.store(true, std::memory_order_release);
    const ULONGLONG start = GetTickCount64();
    while (g_xrThread && !g_submitPaused.load(std::memory_order_acquire)) {
        if (GetTickCount64() - start > 1000) {
            Log_Printf("XRBridge: submit thread didn't park within 1 s - swapchains left at %ux%u", g_eyeWidth,
                g_eyeHeight);
            g_submitPauseRequest.store(false, std::memory_order_release);
            return false;
        }
        Sleep(1);
    }

    DestroyEyeSwapchains();
    for (int slot = 0; slot < 2; ++slot) {
        if (g_d3d11LeftTex[slot]) {
            g_d3d11LeftTex[slot]->Release();
            g_d3d11LeftTex[slot] = nullptr;
        }
        if (g_d3d11RightTex[slot]) {
            g_d3d11RightTex[slot]->Release();
            g_d3d11RightTex[slot] = nullptr;
        }
    }
    const UINT oldW = g_eyeWidth, oldH = g_eyeHeight;
    const bool ok = CreateEyeSwapchains(eyeWidth, eyeHeight);
    g_eyeWidth = eyeWidth;
    g_eyeHeight = eyeHeight;
    g_bridgeReady = false; // EnsureBridgeReady recreates the staged eye textures at the new size
    g_submitPauseRequest.store(false, std::memory_order_release);
    Log_Printf("XRBridge: swapchains rebuilt %ux%u -> %ux%u (%s)", oldW, oldH, eyeWidth, eyeHeight,
        ok ? "ok" : "FAILED");
    return ok;
}

// Asks the runtime again for its recommended eye size - it follows SteamVR's
// and Virtual Desktop's resolution settings, which can change between runs of
// VR mode.
void RefreshRecommendedEyeSize()
{
    uint32_t viewCount = 0;
    if (XR_FAILED(xrEnumerateViewConfigurationViews(g_xrInstance, g_xrSystemId,
            XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, &viewCount, nullptr)) || viewCount == 0)
        return;
    std::vector<XrViewConfigurationView> views(viewCount, { XR_TYPE_VIEW_CONFIGURATION_VIEW });
    if (XR_FAILED(xrEnumerateViewConfigurationViews(g_xrInstance, g_xrSystemId,
            XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, viewCount, &viewCount, views.data())))
        return;
    const UINT w = views[0].recommendedImageRectWidth, h = views[0].recommendedImageRectHeight;
    if (w != g_recommendedEyeWidth || h != g_recommendedEyeHeight)
        Log_Printf("XRBridge: runtime now recommends %ux%u per eye (was %ux%u)", w, h, g_recommendedEyeWidth,
            g_recommendedEyeHeight);
    g_recommendedEyeWidth = w;
    g_recommendedEyeHeight = h;
}

// ---- Ending the session (2026-09-14) -------------------------------------
// VR off used to leave the session running with no image, which Virtual
// Desktop shows as a black screen. Now the session is ended and destroyed, so
// the runtime takes the headset back, and VR on builds a fresh one. The D3D11
// device and the OpenXR instance stay for the whole run.
void DestroySession()
{
    DestroyEyeSwapchains();
    for (int slot = 0; slot < 2; ++slot) {
        if (g_d3d11LeftTex[slot]) {
            g_d3d11LeftTex[slot]->Release();
            g_d3d11LeftTex[slot] = nullptr;
        }
        if (g_d3d11RightTex[slot]) {
            g_d3d11RightTex[slot]->Release();
            g_d3d11RightTex[slot] = nullptr;
        }
    }
    if (g_xrBodyTracker != XR_NULL_HANDLE && g_xrDestroyBodyTrackerFB) {
        g_xrDestroyBodyTrackerFB(g_xrBodyTracker);
        g_xrBodyTracker = XR_NULL_HANDLE;
    }
    if (g_xrLocalSpace != XR_NULL_HANDLE) {
        xrDestroySpace(g_xrLocalSpace);
        g_xrLocalSpace = XR_NULL_HANDLE;
    }
    XrInput_OnSessionEnding();
    if (g_xrSession != XR_NULL_HANDLE) {
        const XrResult r = xrDestroySession(g_xrSession);
        Log_Printf("XRBridge: xrDestroySession -> %s", XrResultName(r));
        g_xrSession = XR_NULL_HANDLE;
    }
    g_xrSessionRunning = false;
    g_xrShouldRender.store(false, std::memory_order_release);
    ResetDashboardCompensation();
    g_pendingSystemRecenter = false;
    g_pendingSystemRecenterTime = 0;
    g_pendingSystemRecenterMs = 0;
    g_pendingSystemRecenterDelayFrames = 0;
    SignalXrFrameTick(false);
    D3D12AddonBridge_Shutdown();
    g_usingD3D12AddonPath = false;
    g_bridgeReady = false;
    g_eyeWidth = 0;
    g_eyeHeight = 0;
    g_xrSessionReady.store(false, std::memory_order_release);
}

// Submit thread, once per loop while a teardown is requested. The polite
// order is: ask the runtime to exit, keep submitting (empty) frames until it
// says STOPPING, end the session (PumpXrEvents does that), then destroy it.
// Returns true when there is nothing to submit this iteration.
bool StepSessionTeardown()
{
    static ULONGLONG s_requestedMs = 0;
    if (g_xrSession == XR_NULL_HANDLE) {
        g_sessionTeardownRequest.store(false, std::memory_order_release);
        return true;
    }
    const ULONGLONG now = GetTickCount64();
    if (g_xrSessionRunning) {
        if (!s_requestedMs) {
            s_requestedMs = now;
            const XrResult r = xrRequestExitSession(g_xrSession);
            Log_Printf("XRBridge: VR off - xrRequestExitSession -> %s", XrResultName(r));
            if (XR_FAILED(r))
                s_requestedMs = now - 10000; // runtime refused: go straight to destroying it
        }
        if (now - s_requestedMs < 2000)
            return false;
        Log_Printf("XRBridge: runtime didn't stop the session within 2 s - destroying it anyway");
    }
    DestroySession();
    s_requestedMs = 0;
    g_sessionTeardownRequest.store(false, std::memory_order_release);
    Log_Printf("XRBridge: session ended - the headset is back with the runtime");
    return true;
}

// 2026-07-29: starts the dedicated submit thread (see XrSubmitThreadProc)
// plus the one-time high-res timer request. THREAD_PRIORITY_HIGHEST to
// minimize this thread's own OS-scheduling jitter, since the whole point
// of decoupling it from the game's render thread is to give the
// runtime's frame-pacing signal a clean, low-jitter path to the
// compositor instead of inheriting the game's own scheduling variance.
void EnsureXrThreadStarted()
{
    if (g_xrThreadStarted)
        return;
    g_xrThreadStarted = true;
    MMRESULT tpResult = timeBeginPeriod(1);
    Log_Printf("XRBridge: timeBeginPeriod(1) -> %d", static_cast<int>(tpResult));
    g_xrThread = CreateThread(nullptr, 0, XrSubmitThreadProc, nullptr, 0, nullptr);
    if (g_xrThread) {
        SetThreadPriority(g_xrThread, THREAD_PRIORITY_HIGHEST);
        Log_Printf("XRBridge: submit thread started");
    } else {
        Log_Printf("XRBridge: CreateThread for submit thread FAILED (err=%lu)", GetLastError());
    }
}

// Paces the (cheap) main-thread copy so the game doesn't spend CPU/GPU
// time re-copying the backbuffer on every single EndScene call when it's
// running far faster than the XR submission rate (previously a real
// concern at >1000fps unthrottled) - mirrors the old OpenVR bridge's
// ShouldSubmitThisCall. Reinstated 2026-07-29 alongside the dedicated
// submit thread; was dead code during the brief synchronous-submission
// period since xrWaitFrame itself paced everything then.
bool ShouldCopyThisCall()
{
    static LARGE_INTEGER freq = {};
    static LARGE_INTEGER last = {};
    static bool freqInit = false;
    if (!freqInit) {
        QueryPerformanceFrequency(&freq);
        freqInit = true;
    }
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    if (last.QuadPart == 0) {
        last = now;
        return true;
    }
    const double elapsedMs = static_cast<double>(now.QuadPart - last.QuadPart) * 1000.0 / static_cast<double>(freq.QuadPart);
    if (elapsedMs < g_targetFrameIntervalMs)
        return false;

    // 2026-09-12: the rate gate above is no longer the real limiter. It was
    // set to 400 Hz deliberately, to oversample against a free-running
    // submit thread so the two clocks couldn't beat and leave stale eye
    // textures - but the game thread and the submit thread share ONE
    // ID3D11DeviceContext, which is serialized between them. At 100+ fps the
    // game was taking that lock hundreds of times a second for frames the
    // headset would never display, starving the thread that actually feeds
    // the compositor. That is why calling up the SteamVR overlay made VR
    // smoother: it throttled the game and handed the context back.
    //
    // Now the producer waits until the submit thread has consumed what it
    // last published. Copies land at the headset's real rate, whatever that
    // is, with no magic number - and frames are no longer stale, because
    // each one carries the pose it was rendered with (see the pose ring).
    // The deadline is a safety valve: if VR stalls or the submit thread is
    // gone, keep refreshing rather than freezing the last image forever.
    constexpr double kUnconsumedDeadlineMs = 100.0;
    if (g_waitForConsumer.load(std::memory_order_relaxed)) {
        const bool consumed = g_eyeConsumedGeneration[kEyeLeft].load(std::memory_order_acquire) >=
            g_eyeGeneration[kEyeLeft].load(std::memory_order_acquire);
        if (!consumed && elapsedMs < kUnconsumedDeadlineMs)
            return false;
    }

    last = now;
    return true;
}

} // namespace

void VRBridge_Install()
{
    Log_Printf("XRBridge: ready (press F7 in-game to enable)");
}

void VRBridge_OnEndScene(IDirect3DDevice9* pGameDevice)
{
    if (g_shuttingDown.load(std::memory_order_acquire))
        return;
    // Page Up/Down, Home/End, Insert, Delete and F7 are menu options now
    // (ui/menu.cpp). VR on/off arrives here as a request, so OpenXR is still
    // only ever touched from this thread.
    const int modeRequest = g_xrModeRequest.exchange(0, std::memory_order_acquire);
    const bool toggleRequested = modeRequest != 0 && (modeRequest == 1) != g_xrModeEnabled;
    if (toggleRequested && !RealD3D9_UsingDgVoodoo()) {
        // Flat-screen install (or Linux/Proton): no dgVoodoo2, so there are no
        // D3D12 frames to send a headset and VR cannot work. Refuse the key
        // outright instead of starting stereo and stranding the player in a
        // split-screen image they have to know about F8 to undo.
        static bool logged = false;
        if (!logged) {
            logged = true;
            Log_Printf("XRBridge: VR request ignored - this is the flat-screen install (no dgVoodoo2 alongside us), "
                       "so there is nothing to send to a headset. First person works exactly as normal.");
        }
        return;
    }
    if (toggleRequested) {
        g_xrModeEnabled = !g_xrModeEnabled;
        Log_Printf("XRBridge: XR mode now %s (menu)", g_xrModeEnabled ? "ON" : "OFF");

        if (g_xrModeEnabled) {
            g_haveEyeViews = false;
            g_haveEyeReference[0] = false;
            g_haveEyeReference[1] = false;
            g_xrPoseLocked = false;
            g_framesSincePoseLock = 0;
            g_deltaLogCount[0] = 0;
            g_deltaLogCount[1] = 0;
            g_realContentFrameCount = 0;
            g_placeholderModeEverActive = false;
            // Retried, not tried once (2026-09-21).
            //
            // This was a one-shot latch: the first attempt failed and every F7
            // afterwards went straight to "failed" without asking the runtime
            // again, for the rest of the session. A SteamVR tester hit exactly
            // that. SteamVR's OpenXR runtime answers xrCreateInstance with
            // XR_ERROR_INSTANCE_LOST while it cannot reach vrserver - which is
            // what happens while SteamVR is still starting, or when it was
            // started after the game - so pressing F7 a moment too early locked
            // them out until they restarted RE5. Nothing about that failure is
            // permanent, so nothing about our response to it should be.
            //
            // Two seconds between attempts, so holding the key or mashing it
            // does not hammer a runtime that is busy coming up.
            static unsigned long long s_lastInitAttemptMs = 0;
            const unsigned long long nowInit = GetTickCount64();
            if (!g_xrInitialized && (!g_xrInitAttempted || nowInit - s_lastInitAttemptMs >= 2000)) {
                if (g_xrInitAttempted)
                    Log_Printf("XRBridge: trying the OpenXR runtime again");
                g_xrInitAttempted = true;
                s_lastInitAttemptMs = nowInit;
                g_xrInitialized = InitOpenXRInstanceAndSystem();
            } else if (g_xrInitialized) {
                RefreshRecommendedEyeSize();
            }
            if (!g_xrInitialized) {
                // TEN MILLISECONDS IS NOT A FAIR CHANCE (2026-09-28, from the
                // first SteamVR log we have ever had).
                //
                //   21:38:15.463  active runtime manifest is steamxr_win32.json
                //   21:38:15.473  xrCreateInstance failed -> -13
                //
                // Ten milliseconds between finding SteamVR and giving up on
                // it. XR_ERROR_INSTANCE_LOST there does not mean "no headset",
                // it means the runtime could not reach vrserver - and
                // SteamVR STARTS vrserver in response to exactly this call.
                // It simply takes several seconds to do it, sometimes twenty.
                //
                // Virtual Desktop and Meta both keep their service running
                // already, so they answer instantly and we never noticed. On
                // SteamVR we asked, were told "not yet", switched VR off and
                // reported no headset - which is precisely what "SteamVR
                // alone does not work" looks like from the outside.
                //
                // So stay armed and keep asking. F7 again cancels.
                g_xrWaitingUntilMs = GetTickCount64() + 45000;
                Log_Printf("XRBridge: the runtime is not ready yet - staying on and asking again every 2 s "
                           "for 45 s. If it is still starting, VR will come on by itself. Press F7 again to "
                           "stop waiting.");
            } else {
                // Only split the screen once we know there is somewhere to
                // send the two halves. Turning it on before this point left
                // anyone without a headset staring at a side-by-side image
                // with no obvious way back - F7 again wouldn't undo it.
                StereoTest_SetEnabled(true);
                g_xrOutputOn.store(true, std::memory_order_release);
            }
        } else {
            g_xrOutputOn.store(false, std::memory_order_release);
            StereoTest_SetEnabled(false);
            RenderSize_ExitVR(); // the player's own resolution comes back
            if (g_xrSessionReady.load(std::memory_order_acquire))
                g_sessionTeardownRequest.store(true, std::memory_order_release);
        }
    }

    // Still waiting for a runtime that was busy coming up.
    if (g_xrModeEnabled && !g_xrInitialized && g_xrWaitingUntilMs) {
        const unsigned long long nowWait = GetTickCount64();
        if (nowWait >= g_xrWaitingUntilMs) {
            g_xrWaitingUntilMs = 0;
            g_xrModeEnabled = false;
            Log_Printf("XRBridge: gave up waiting for the OpenXR runtime after 45 s - VR is off. Start the "
                       "runtime, wait for the headset to show as ready, then press F7 again.");
        } else {
            static unsigned long long s_nextTryMs = 0;
            if (nowWait >= s_nextTryMs) {
                s_nextTryMs = nowWait + 2000;
                Log_Printf("XRBridge: asking the OpenXR runtime again");
                g_xrInitialized = InitOpenXRInstanceAndSystem();
                if (g_xrInitialized) {
                    g_xrWaitingUntilMs = 0;
                    Log_Printf("XRBridge: the runtime came up - starting VR");
                    StereoTest_SetEnabled(true);
                    g_xrOutputOn.store(true, std::memory_order_release);
                }
            }
        }
    }

    if (!g_xrModeEnabled || !g_xrInitialized)
        return;

    // Full resolution per eye: RE5 switches to the VR size first, and nothing
    // is built or copied until it has - the headset images are sized from the
    // frame, once per session (render/render_size.cpp).
    if (!RenderSize_EnterVR(pGameDevice, g_recommendedEyeWidth, g_recommendedEyeHeight))
        return;
    // VR switched off and straight back on: the old session is still being
    // ended on the submit thread. The new one is built once it's gone.
    if (g_sessionTeardownRequest.load(std::memory_order_acquire))
        return;

    if (!g_xrSessionReady && !D3D12AddonBridge_WarmUp())
        return;

    if (!g_xrSessionReady) {
        IDirect3DSurface9* backbuffer = nullptr;
        UINT w = 1280, h = 720;
        if (SUCCEEDED(pGameDevice->GetBackBuffer(0, 0, D3DBACKBUFFER_TYPE_MONO, &backbuffer)) && backbuffer) {
            D3DSURFACE_DESC desc = {};
            backbuffer->GetDesc(&desc);
            backbuffer->Release();
            w = desc.Width;
            h = desc.Height;
        }
        // Park the submit thread before creating a new OpenXR session so it cannot
        // call xrPollEvent concurrently with xrCreateSession (which crashes
        // SteamVR's 32-bit vrclient.dll when returning from Flat Vanilla).
        if (g_xrThread) {
            g_submitPauseRequest.store(true, std::memory_order_release);
            const ULONGLONG parkStart = GetTickCount64();
            while (!g_submitPaused.load(std::memory_order_acquire) && (GetTickCount64() - parkStart < 1000))
                Sleep(1);
        }
        if (!CreateXrSessionAndSwapchains(w / 2, h, D3DFMT_A8R8G8B8)) {
            if (g_xrThread)
                g_submitPauseRequest.store(false, std::memory_order_release);
            Log_Printf("XRBridge: session/swapchain setup failed, turning XR mode back off");
            g_xrModeEnabled = false;
            g_xrOutputOn.store(false, std::memory_order_release);
            RenderSize_ExitVR();
            StereoTest_SetEnabled(false); // don't strand them in split-screen
            return;
        }
        g_xrSessionReady = true;
        if (g_xrThread)
            g_submitPauseRequest.store(false, std::memory_order_release);
        EnsureXrThreadStarted();
    } else if (g_usingD3D12AddonPath) {
        // The eyes are always half of the frame RE5 is rendering now; if that
        // isn't what the swapchains were built for, rebuild them.
        IDirect3DSurface9* backbuffer = nullptr;
        if (SUCCEEDED(pGameDevice->GetBackBuffer(0, 0, D3DBACKBUFFER_TYPE_MONO, &backbuffer)) && backbuffer) {
            D3DSURFACE_DESC desc = {};
            backbuffer->GetDesc(&desc);
            backbuffer->Release();
            const UINT eyeW = desc.Width / 2, eyeH = desc.Height;
            if (RenderSize_IsHoldingVrSize()) {
                RenderSizeStatus rs;
                RenderSize_GetStatus(rs);
                if (rs.vrWidth && rs.vrHeight && (desc.Width != rs.vrWidth || desc.Height != rs.vrHeight))
                    return;
            }
            static ULONGLONG s_lastRebuildFailMs = 0;
            if ((eyeW != g_eyeWidth || eyeH != g_eyeHeight) && eyeW && eyeH &&
                GetTickCount64() - s_lastRebuildFailMs > 5000) {
                if (!RebuildEyeSwapchains(eyeW, eyeH))
                    s_lastRebuildFailMs = GetTickCount64();
                return;
            }
        }
    }

    if (!EnsureBridgeReady(pGameDevice))
        return;

    if (!ShouldCopyThisCall())
        return;

    // Always write into the slot that ISN'T currently front (i.e. not the
    // one the submit path might be mid-read of) - see g_eyeFrontIndex's
    // comment. Only publish the new front index (making this write visible
    // to the reader) after the write fully succeeds.
    const int leftBackSlot = 1 - g_eyeFrontIndex[kEyeLeft].load(std::memory_order_acquire);
    const int rightBackSlot = 1 - g_eyeFrontIndex[kEyeRight].load(std::memory_order_acquire);

    bool okLeft = false;
    bool okRight = false;

    if (g_usingD3D12AddonPath && g_directAddonSubmit.load(std::memory_order_relaxed)) {
        // Direct submit: the submit thread reads the addon's frame itself, so
        // there is nothing for the game thread to stage and no reason for it
        // to touch the shared D3D11 context at all. See g_directAddonSubmit.
        return;
    } else if (g_usingD3D12AddonPath) {
        // No D3D9 backbuffer/CPU readback at all in this path - straight
        // GPU-side CopySubresourceRegion from the addon's shared D3D12
        // frame (already opened as a D3D11 texture) into both eye slots.
        okLeft = okRight = D3D12AddonBridge_CopyToEyeSlots(g_d3d11Context,
            g_d3d11LeftTex[leftBackSlot], g_d3d11RightTex[rightBackSlot], g_eyeWidth, g_eyeHeight);
    } else {
        IDirect3DSurface9* backbuffer = nullptr;
        if (FAILED(pGameDevice->GetBackBuffer(0, 0, D3DBACKBUFFER_TYPE_MONO, &backbuffer)) || !backbuffer)
            return;

        RECT leftRect = { 0, 0, static_cast<LONG>(g_eyeWidth), static_cast<LONG>(g_eyeHeight) };
        RECT rightRect = { static_cast<LONG>(g_eyeWidth), 0, static_cast<LONG>(g_eyeWidth) * 2, static_cast<LONG>(g_eyeHeight) };

        okLeft = CopyHalfToEye(pGameDevice, backbuffer, leftRect, g_gameLeftCrop, g_gameLeftSysMem, g_bridgeLeftSysMem, g_bridgeLeftSurf[leftBackSlot], "left");
        okRight = CopyHalfToEye(pGameDevice, backbuffer, rightRect, g_gameRightCrop, g_gameRightSysMem, g_bridgeRightSysMem, g_bridgeRightSurf[rightBackSlot], "right");

        backbuffer->Release();
    }

    if (okLeft) {
        // Tag the slot with the pose the game actually rendered these
        // pixels with, before publishing it - the submit thread reads the
        // tag only after seeing the new front index, so it can never pick
        // up a slot whose pose hasn't been written yet.
        g_slotPoseId[leftBackSlot].store(g_poseOfPresentedFrame.load(std::memory_order_acquire),
            std::memory_order_release);
        g_eyeFrontIndex[kEyeLeft].store(leftBackSlot, std::memory_order_release);
        g_eyeGeneration[kEyeLeft].fetch_add(1, std::memory_order_release);
    }
    if (okRight) {
        g_eyeFrontIndex[kEyeRight].store(rightBackSlot, std::memory_order_release);
        g_eyeGeneration[kEyeRight].fetch_add(1, std::memory_order_release);
    }

    static bool loggedFirstCopy = false;
    if (!loggedFirstCopy && okLeft && okRight) {
        loggedFirstCopy = true;
        Log_Printf("XRBridge: first successful eye copy (submit thread handles headset delivery)");
    }
    static UINT64 g_copyCount = 0;
    ++g_copyCount;
    if (!okLeft || !okRight) {
        Log_Printf("XRBridge: eye copy FAILED (count=%llu) okLeft=%d okRight=%d", g_copyCount, okLeft, okRight);
    } else if (g_copyCount % 300 == 0) {
        Log_Printf("XRBridge: copy heartbeat count=%llu", g_copyCount);
    }
}

XRBridgePoseId VRBridge_GetCurrentPoseId()
{
    return g_currentPoseId.load(std::memory_order_acquire);
}

void VRBridge_PreTagPresentedSlot(XRBridgePoseId poseId)
{
    if (poseId == 0)
        return;
    if (g_directAddonSubmit.load(std::memory_order_relaxed)) {
        const int front = D3D12AddonBridge_GetFrontSlot();
        if (front >= 0 && front < 2) {
            const int nextSlot = 1 - front;
            g_addonSlotPoseId[nextSlot].store(poseId, std::memory_order_release);
        }
    }
}

void VRBridge_NoteFramePresented(XRBridgePoseId poseId)
{
    g_framesPresented.fetch_add(1, std::memory_order_relaxed);
    g_poseOfPresentedFrame.store(poseId, std::memory_order_release);
    if (poseId != 0) {
        RenderedPose& entry = g_poseRing[poseId % kPoseRingSize];
        if (entry.id.load(std::memory_order_acquire) == poseId)
            entry.presentedMs.store(NowMillis(), std::memory_order_release);
    }

    // Direct-submit path: nothing of ours stages this frame, so tag the
    // addon's own slot here instead - dgVoodoo has just published into it
    // during the Present we are returning from.
    if (g_directAddonSubmit.load(std::memory_order_relaxed)) {
        const int slot = D3D12AddonBridge_GetFrontSlot();
        if (slot >= 0 && slot < 2)
            g_addonSlotPoseId[slot].store(poseId, std::memory_order_release);
    }
}

bool VRBridge_GetTrackingFrame(float outRows[9])
{
    if (!outRows || !g_xrOutputOn.load(std::memory_order_acquire))
        return false;
    AcquireSRWLockShared(&g_eyeViewsLock);
    const bool have = g_haveTrackingFrame;
    if (have)
        std::memcpy(outRows, g_trackingFrame, sizeof(g_trackingFrame));
    ReleaseSRWLockShared(&g_eyeViewsLock);
    return have;
}

bool VRBridge_GetUpperBodyPose(XRBridgeUpperBodyPose& out)
{
    if (!g_xrOutputOn.load(std::memory_order_acquire))
        return false;
    AcquireSRWLockShared(&g_eyeViewsLock);
    const bool have = g_upperBodyPose.active;
    if (have)
        out = g_upperBodyPose;
    ReleaseSRWLockShared(&g_eyeViewsLock);
    return have;
}

bool VRBridge_GetEyeViews(XRBridgeEyeView& outLeft, XRBridgeEyeView& outRight, XRBridgePoseId* outPoseId)
{
    // VR off: no head pose, so the camera, culling and stereo all go back to
    // flat-screen behaviour even though the session keeps running.
    if (!g_xrOutputOn.load(std::memory_order_acquire))
        return false;
    AcquireSRWLockShared(&g_eyeViewsLock);
    const bool have = g_haveEyeViews;
    if (have) {
        outLeft = g_eyeViews[kEyeLeft];
        outRight = g_eyeViews[kEyeRight];
        if (outPoseId)
            *outPoseId = g_eyeViewsPoseId;
    }
    ReleaseSRWLockShared(&g_eyeViewsLock);
    return have;
}

bool VRBridge_GetEyeViewsAndHands(XRBridgeEyeView& left, XRBridgeEyeView& right,
    XRBridgeHandSnapshot hands[2], XRBridgePoseId* outPoseId)
{
    if (!g_xrOutputOn.load(std::memory_order_acquire))
        return false;
    AcquireSRWLockShared(&g_eyeViewsLock);
    const bool have = g_haveEyeViews;
    if (have) {
        left = g_eyeViews[kEyeLeft];
        right = g_eyeViews[kEyeRight];
        if (hands) {
            hands[0] = g_eyeViewHands[0];
            hands[1] = g_eyeViewHands[1];
        }
        if (outPoseId)
            *outPoseId = g_eyeViewsPoseId;
    }
    ReleaseSRWLockShared(&g_eyeViewsLock);
    return have;
}

void VRBridge_RequestRecenter(const char* source)
{
    g_recenterRequested.store(true, std::memory_order_release);
    Log_Printf("XRBridge: recenter requested (%s)", source ? source : "?");
}

// ---- In-game menu (2026-09-13) -----------------------------------------
VRBridgeSettings VRBridge_GetSettings()
{
    VRBridgeSettings s;
    s.headRotationGain = g_headRotationGain.load(std::memory_order_relaxed);
    s.headPredictMs = g_headPredictMs.load(std::memory_order_relaxed);
    s.directSubmit = g_directAddonSubmit.load(std::memory_order_relaxed);
    s.waitForConsumer = g_waitForConsumer.load(std::memory_order_relaxed);
    return s;
}

void VRBridge_ApplySettings(const VRBridgeSettings& in)
{
    VRBridgeSettings s = in;
    s.headRotationGain = (std::min)((std::max)(s.headRotationGain, kHeadGainMin), kHeadGainMax);
    s.headPredictMs = (std::min)((std::max)(s.headPredictMs, 0.0f), kHeadPredictMax);
    const VRBridgeSettings old = VRBridge_GetSettings();
    g_headRotationGain.store(s.headRotationGain, std::memory_order_relaxed);
    g_headPredictMs.store(s.headPredictMs, std::memory_order_relaxed);
    g_directAddonSubmit.store(s.directSubmit, std::memory_order_relaxed);
    g_waitForConsumer.store(s.waitForConsumer, std::memory_order_relaxed);
    if (s.headRotationGain != old.headRotationGain || s.headPredictMs != old.headPredictMs)
        Log_Printf("XRBridge: head rotation gain %.2fx, prediction %.0f ms", s.headRotationGain, s.headPredictMs);
    if (s.directSubmit != old.directSubmit)
        Log_Printf("XRBridge: direct submit %s", s.directSubmit ? "ON" : "OFF");
    if (s.waitForConsumer != old.waitForConsumer)
        Log_Printf("XRBridge: producer %s", s.waitForConsumer ? "WAITS for the submit thread" : "always refreshes");
}

void VRBridge_Shutdown(const char* why)
{
    static std::atomic<bool> s_done{ false };
    if (s_done.exchange(true))
        return;
    g_shuttingDown.store(true, std::memory_order_release);
    g_xrOutputOn.store(false, std::memory_order_release);
    g_xrShouldRender.store(false, std::memory_order_release);
    SignalXrFrameTick(false);
    if (!g_xrInitialized && !g_d3d11Device)
        return; // VR never started this run: nothing to shut down
    Log_Printf("XRBridge: shutting down (%s)", why ? why : "?");

    // The game closing with VR objects still alive crashed inside d3d11.dll
    // every time (0xC0000005 at DEDEDEDE on the main thread, user-confirmed
    // 2026-09-14 as happening on exit): Windows killed the submit thread
    // mid-call and then tore the device down underneath it. So: stop the
    // thread, then release everything in order, while the process is still
    // intact.
    if (g_xrThread) {
        g_submitExit.store(true, std::memory_order_release);
        const DWORD waited = WaitForSingleObject(g_xrThread, 2000);
        Log_Printf("XRBridge: submit thread %s", waited == WAIT_OBJECT_0 ? "stopped" : "did NOT stop within 2 s");
        CloseHandle(g_xrThread);
        g_xrThread = nullptr;
    }
    if (g_xrSession != XR_NULL_HANDLE)
        DestroySession();
    if (g_d3d11Context) {
        g_d3d11Context->ClearState();
        g_d3d11Context->Flush();
        g_d3d11Context->Release();
        g_d3d11Context = nullptr;
    }
    if (g_d3d11Device) {
        g_d3d11Device->Release();
        g_d3d11Device = nullptr;
    }
    XrInput_OnInstanceDestroyed();
    if (g_xrInstance != XR_NULL_HANDLE) {
        xrDestroyInstance(g_xrInstance);
        g_xrInstance = XR_NULL_HANDLE;
    }
    Log_Printf("XRBridge: shut down cleanly");
}

void VRBridge_RequestXrMode(bool on)
{
    g_xrModeRequest.store(on ? 1 : 2, std::memory_order_release);
}

bool VRBridge_IsAvailable()
{
    return RealD3D9_UsingDgVoodoo();
}

void VRBridge_GetStatus(VRBridgeStatus& out)
{
    out = VRBridgeStatus{};
    out.available = RealD3D9_UsingDgVoodoo();
    out.modeEnabled = g_xrModeEnabled;
    out.initFailed = g_xrInitAttempted && !g_xrInitialized;
    out.sessionRunning = g_xrSessionRunning;
    out.runtimeName = g_statusRuntimeName;
    out.systemName = g_statusSystemName;
    out.recommendedEyeWidth = g_recommendedEyeWidth;
    out.recommendedEyeHeight = g_recommendedEyeHeight;
    out.eyeWidth = g_eyeWidth;
    out.eyeHeight = g_eyeHeight;
    out.predictedDisplayPeriodMs = g_statusPredictedPeriodMs.load(std::memory_order_relaxed);
    out.submitHz = g_xrSessionRunning ? g_statusSubmitHz.load(std::memory_order_relaxed) : 0.0f;
    out.requestedRefreshHz = g_requestedRefreshHz.load(std::memory_order_relaxed);
    out.runtimeHalvingUs = g_xrSessionRunning && g_runtimeHalvingUs.load(std::memory_order_relaxed);
    out.imageAgeMs = g_statusImageAgeMs.load(std::memory_order_relaxed);
}

bool VRBridge_IsSessionRunning()
{
    return g_xrSessionRunning && g_xrOutputOn.load(std::memory_order_acquire)
        && !g_shuttingDown.load(std::memory_order_acquire);
}

float VRBridge_GetNominalDisplayPeriodMs()
{
    float p = g_nominalPeriodMs.load(std::memory_order_relaxed);
    if (p >= 5.0f && p <= 25.0f)
        return p;
    p = g_statusPredictedPeriodMs.load(std::memory_order_relaxed);
    if (p >= 5.0f && p <= 25.0f)
        return p;
    return 0.0f;
}

void VRBridge_WaitForNextFrameTick()
{
    static uint64_t s_lastSeenSeq = 0;
    if (!VRBridge_IsSessionRunning() || !g_xrShouldRender.load(std::memory_order_acquire)) {
        s_lastSeenSeq = g_xrFrameSeq.load(std::memory_order_acquire);
        return;
    }
    const float periodMs = VRBridge_GetNominalDisplayPeriodMs();
    const DWORD timeoutMs = (periodMs >= 5.0f && periodMs <= 25.0f)
        ? static_cast<DWORD>(periodMs * 1.5f + 2.0f)
        : 25u;
    AcquireSRWLockExclusive(&g_xrTickLock);
    uint64_t cur = g_xrFrameSeq.load(std::memory_order_acquire);
    if (cur == s_lastSeenSeq) {
        const ULONGLONG deadline = GetTickCount64() + timeoutMs;
        while (cur == s_lastSeenSeq && VRBridge_IsSessionRunning()
            && g_xrShouldRender.load(std::memory_order_acquire)) {
            const ULONGLONG now = GetTickCount64();
            if (now >= deadline)
                break;
            SleepConditionVariableSRW(&g_xrTickCv, &g_xrTickLock,
                static_cast<DWORD>(deadline - now), 0);
            cur = g_xrFrameSeq.load(std::memory_order_acquire);
        }
    }
    s_lastSeenSeq = cur;
    ReleaseSRWLockExclusive(&g_xrTickLock);
}

void VRBridge_ApplyDashboardStageComp(float posMeters[3], float rotMat3[9])
{
    DashCompState snap{};
    AcquireSRWLockShared(&g_dashCompLock);
    snap = g_dashCompPublished;
    ReleaseSRWLockShared(&g_dashCompLock);
    ApplyDashCompTransform(snap, posMeters, rotMat3);
}
