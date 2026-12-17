#pragma once

#include <d3d9.h>

// Phase 5: replaces the OpenVR bridge (openvr_bridge.cpp/.h, kept on disk
// unreferenced as a rollback reference - not part of the build anymore)
// with an OpenXR bridge, same overall job: get stereo_test.cpp's
// scissor-split dual-rendered frame into the headset. Driven by the user's
// direct experience that OpenXR runs meaningfully better than legacy
// OpenVR, and confirmed technically viable on this machine specifically:
// unlike the fear-vr reference project (which needed a two-process x86/x64
// split because 32-bit OpenXR was unregistered on their machine), this
// machine's registry has BOTH bitnesses registered
// (HKLM\SOFTWARE\Khronos\OpenXR\1 and ...\WOW6432Node\Khronos\OpenXR\1),
// both pointing at Virtual Desktop's own OpenXR runtime - so a 32-bit
// OpenXR client (this DLL, injected into the 32-bit re5dx9.exe) can talk
// to it directly, in-process, exactly like the OpenVR bridge did. Verify
// this assumption still holds before ever attempting the two-process split
// fear-vr needed - it's a real, larger undertaking, not a drop-in.
//
// The D3D9->D3D9Ex->D3D11 pixel pipeline (game backbuffer crop via
// StretchRect -> GetRenderTargetData into system memory -> memcpy -> a
// D3D9Ex shared texture -> opened as a real D3D11 texture) is UNCHANGED
// from the OpenVR version - that part has nothing to do with OpenVR vs
// OpenXR, it's the unavoidable classic-D3D9-device CPU readback path (see
// fear-vr's own docs/M2-D3D9-BRIDGE.md, which independently arrived at the
// identical technique for the identical reason). What changes is only the
// "hand the finished per-eye D3D11 texture to the runtime" step:
// vr::VRCompositor()->Submit() is replaced by acquiring an OpenXR
// swapchain image and CopyResource-ing into it, and WaitGetPoses is
// replaced by xrWaitFrame/xrLocateViews, which - unlike OpenVR - hands us
// each eye's real position, orientation, AND asymmetric FOV directly,
// every frame, already correctly incorporating real IPD and any lens
// toe-in. stereo_test.cpp's BeginStereoDraw now consumes this directly:
// the old manual g_rightEyeYawDegrees hack is gone (real per-eye toe-in
// replaces it), and g_fovWidenMultiplier is kept only as a live-tunable
// extra widen layered on top of the real per-eye FOV, not a replacement
// for it.
void VRBridge_Install();

// Call once per frame from the EndScene hook, after the game's own
// rendering for that frame is completely finished (so the backbuffer
// contains the final, fully composited/tonemapped side-by-side image) but
// before anything else (like the Phase 0 debug quad) draws on top of it.
void VRBridge_OnEndScene(IDirect3DDevice9* pGameDevice);

// One eye's real, runtime-provided view data from the most recent
// xrLocateViews call - replaces the OpenVR bridge's separate
// GetHeadDeltaRotation/GetRealFovScale/GetEyeToHeadRotation getters, since
// OpenXR already folds head tracking, real IPD, and any lens toe-in
// together into one authoritative per-eye pose, refreshed every frame
// (not queried once at startup like the old FOV/toe-in data was).
struct XRBridgeEyeView {
    // Position in the XR reference space, in real meters - NOT RE5
    // render-space units. stereo_test.cpp still owns the meters-to-
    // render-units conversion for its camera position offset (no more
    // confirmed conversion exists than the OpenVR version had - see
    // project memory on the render-space-is-centimeters hypothesis).
    float positionMeters[3];
    // Row-major 3x3 rotation DELTA (rows = Right/Up/Forward), already
    // recentered relative to this eye's own orientation at the moment XR
    // mode was last turned on (recentered each time, same pattern as the
    // old OpenVR bridge's head-delta) - directly composable onto RE5's own
    // camera basis via stereo_test.cpp's ApplyHeadRotation, exactly like
    // the old single shared head delta was, just now real per-eye data
    // (naturally includes any real lens toe-in the runtime reports,
    // instead of a single shared head rotation plus a hand-tuned yaw
    // hack). NOT a raw absolute quaternion - the conversion (via
    // QuaternionToMat3 in mat3.h) and recentering both already happened
    // inside the bridge, mirroring where the OpenVR version's head-delta
    // math lived.
    float rotationDelta[9];
    // Real asymmetric per-eye FOV, in radians, straight from OpenXR's
    // XrFovf (angleLeft/angleDown are negative, angleRight/angleUp
    // positive, by OpenXR convention) - the exact physical frustum, not a
    // symmetric approximation.
    float angleLeft;
    float angleRight;
    float angleUp;
    float angleDown;
};

// Returns the most recently located left/right eye views. False if no
// valid frame has been located yet (XR mode off, or no frames since it was
// turned on), in which case callers should fall back to their own
// non-head-tracked behavior.
// Identifies one located head pose, so a drawn frame can say which pose it
// belongs to. See VRBridge_NoteFramePresented.
using XRBridgePoseId = unsigned long long;

// The pose id is the one these views were located with, read under the same
// lock: tagging the drawn frame with anything else is a head-speed-sized
// error in the compositor.
struct XRBridgeHandSnapshot {
    bool valid = false;
    float posMeters[3] = { 0.0f, 0.0f, 0.0f };
    float rot[9] = { 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f };
};

bool VRBridge_GetEyeViews(XRBridgeEyeView& outLeft, XRBridgeEyeView& outRight, XRBridgePoseId* outPoseId = nullptr);
bool VRBridge_GetEyeViewsAndHands(XRBridgeEyeView& left, XRBridgeEyeView& right,
    XRBridgeHandSnapshot hands[2], XRBridgePoseId* outPoseId = nullptr);

// The yaw-only reference the head deltas are measured against: rows 0, 1 and
// 2 are the right, up and forward axes of "straight ahead", in the runtime's
// raw tracking space. A controller position comes out of xrLocateSpace in that
// raw space, so to put a hand where the player is holding it, take the offset
// from the head and read it off against these three rows. False before the
// reference has been captured, or while XR output is off.
bool VRBridge_GetTrackingFrame(float outRows[9]);

// Quest 3 Inside-Out Upper Body Tracking (XR_FB_body_tracking + 3-point biomechanical estimator).
struct XRBridgeUpperBodyPose {
    bool active = false;            // true when hardware XR_FB_body_tracking OR inside-out estimator is active
    bool hardwareTracked = false;   // true when XR_FB_body_tracking is supplying live camera/IMU joints
    float confidence = 0.0f;
    bool haveNeck = false;
    float neckMeters[3] = {};       // Cervical neck pivot in g_xrLocalSpace
    float uprightHeadMeters[3] = {}; // Pitch/roll-compensated head anchor above neck in g_xrLocalSpace
    bool haveChest = false;
    float chestMeters[3] = {};      // Upper chest/sternum in g_xrLocalSpace
    float chestForward[3] = {};     // Horizontal torso forward direction in g_xrLocalSpace
    float chestRight[3] = {};       // Horizontal torso right direction in g_xrLocalSpace
    float torsoYawDeg = 0.0f;       // Upper-body/chest yaw in degrees right of reference (decoupled from pure head turns)
    float waistYawDeg = 0.0f;       // Hips/waist yaw in degrees right of reference
    bool haveHips = false;
    float hipsMeters[3] = {};       // Hips/pelvis in g_xrLocalSpace
    bool haveClav[2] = {};
    float clavMeters[2][3] = {};    // Left(0)/Right(1) clavicle in g_xrLocalSpace
    bool haveShoulder[2] = {};
    float shoulderMeters[2][3] = {}; // Left(0)/Right(1) shoulder (upper arm root) in g_xrLocalSpace
    bool haveElbow[2] = {};
    float elbowMeters[2][3] = {};   // Left(0)/Right(1) elbow in g_xrLocalSpace
    bool haveWrist[2] = {};
    float wristMeters[2][3] = {};   // Left(0)/Right(1) wrist in g_xrLocalSpace
    bool haveHipsRot = false;
    float hipsRot[9] = {};          // Hardware waist/pelvis orientation in g_xrLocalSpace
    bool haveFoot[2] = {};
    float footMeters[2][3] = {};    // Left(0)/Right(1) foot tracker in g_xrLocalSpace
    float footRot[2][9] = {};       // Left(0)/Right(1) foot tracker orientation
    bool haveKnee[2] = {};
    float kneeMeters[2][3] = {};    // Left(0)/Right(1) knee tracker in g_xrLocalSpace
};
bool VRBridge_GetUpperBodyPose(XRBridgeUpperBodyPose& out);

// ---- Rendered-pose tracking (2026-09-12) -------------------------------
// A tester reported VR being janky and twitchy while the desktop split view
// was perfectly smooth. Cause: xrEndFrame was submitting the pose from the
// submit thread's OWN latest xrLocateViews, but the pixels were rendered by
// the game some frames earlier from an older pose. Claiming a newer pose
// than the image was drawn with makes the compositor reproject the wrong
// way, so every head movement lurches and settles - and it is invisible on
// the desktop mirror, which does no reprojection at all.
//
// The fix is to submit the pose the image was ACTUALLY rendered with:
//   * the render thread latches a pose id along with the eye views,
//   * at Present it tags the frame the addon just published with that id,
//   * the submit thread looks the id back up and submits that pose.
//
// Ids are opaque and monotonic; 0 means "none".

// The id of the eye views most recently published by the submit thread.
// Latch this in the same breath as VRBridge_GetEyeViews.
XRBridgePoseId VRBridge_GetCurrentPoseId();

// Call from the PrePresent hook BEFORE oPresent runs to pre-tag the incoming addon slot
// with the pose id that this frame was rendered with, eliminating submit-thread races.
void VRBridge_PreTagPresentedSlot(XRBridgePoseId poseId);

// Call from the Present hook AFTER the game has finished the frame,
// passing the pose id that frame was rendered with. Associates it with
// whichever addon slot the producer just published.
void VRBridge_NoteFramePresented(XRBridgePoseId poseId);

// Reset view: the next usable head pose becomes "forward" again, yaw only -
// up and down stay tied to gravity. Safe from any thread. source is for the log.
void VRBridge_RequestRecenter(const char* source);

// ---- In-game menu (ui/menu.cpp) -----------------------------------------
// What Page Up/Down, Home/End, Insert and Delete used to change.
struct VRBridgeSettings {
    float headRotationGain = 1.0f; // 1.0 = 1:1 with your neck
    float headPredictMs = 0.0f;    // head-rotation prediction, 0 = off
    bool directSubmit = true;      // developer
    bool waitForConsumer = false;  // developer
};
VRBridgeSettings VRBridge_GetSettings();
void VRBridge_ApplySettings(const VRBridgeSettings& s);

// VR on/off (was F7). Handled on the render thread at the next EndScene;
// ignored on a flat-screen install. Safe from any thread.
void VRBridge_RequestXrMode(bool on);
// Game closing: stops the submit thread and releases the session, device and
// instance in order, before Windows tears the process down. Idempotent.
void VRBridge_Shutdown(const char* why);
// True when dgVoodoo2 is installed alongside us, i.e. VR can work at all.
bool VRBridge_IsAvailable();

struct VRBridgeStatus {
    bool available = false;      // dgVoodoo2 install
    bool modeEnabled = false;    // VR switched on
    bool initFailed = false;     // no runtime / no headset last time we tried
    bool sessionRunning = false;
    const char* runtimeName = "";
    const char* systemName = "";
    unsigned recommendedEyeWidth = 0, recommendedEyeHeight = 0;
    unsigned eyeWidth = 0, eyeHeight = 0; // what we actually send per eye
    float predictedDisplayPeriodMs = 0.0f;
    float submitHz = 0.0f;
    float imageAgeMs = 0.0f;
    float requestedRefreshHz = 0.0f; // what the headset agreed to
    bool runtimeHalvingUs = false;   // it is pacing us well under that and inventing the rest
};
void VRBridge_GetStatus(VRBridgeStatus& out);

// Dynamic headset refresh-rate pacing helpers (72/80/90/120/144 Hz).
bool VRBridge_IsSessionRunning();
float VRBridge_GetNominalDisplayPeriodMs();
void VRBridge_WaitForNextFrameTick();

// If SteamVR dashboard STAGE-shift compensation is active, transforms a raw
// STAGE-space position (in meters) and optional row-major 3x3 basis
// (Right/Up/Forward rows) into the compensated gameplay STAGE space so HMD,
// controllers, and trackers stay in one consistent coordinate frame.
void VRBridge_ApplyDashboardStageComp(float posMeters[3], float rotMat3[9]);
