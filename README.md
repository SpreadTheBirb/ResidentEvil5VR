# Resident Evil 5 VR (Kentyo Fork — WIP)

**Work in Progress** fork of [**SpreadTheBirb/ResidentEvil5VR**](https://github.com/SpreadTheBirb/ResidentEvil5VR) (`v0.5.0a`)

[![Support on Ko-fi](https://ko-fi.com/img/githubbutton_sm.svg)](https://ko-fi.com/kentyo)

## Install
1. Download **`RE5VR-Kentypoo-Full-VR.zip`** from **[Releases](../../releases)** and extract all 6 files into `...\Steam\steamapps\common\Resident Evil 5\` next to `re5dx9.exe`.
2. Recommended: apply the [4GB Patch](https://ntcore.com/4gb-patch/) to `re5dx9.exe` to prevent 32-bit memory stutters.
3. Launch via Steam using SteamVR or Virtual Desktop (VDXR)
4. **VR Menu:** **Insert**, **Ctrl+M**, or **click both sticks (`L3 + R3`)**. *(Uninstall: delete the 6 extracted files.)*

> **Antivirus note:** `d3d9_dgvoodoo.dll` (dgVoodoo2) can trigger false positives in some AV scanners.

## What's Changed (WIP)
- **Weapons & Reloading:** 1:1 weapon grip, can manualy toggle lasers, improved two-hand gun grips, also works with a real life gunstock, has 3 different reload modes (automatic, manual, and realistic), button slide-lock release, head-aimed sniper scoping(alpha, not accurate yet). *(Tuned on M92F, SIG P226, MP5, VZ61, shotguns, and sniper; other guns may still need tweaks.)*
- **Melee & Physics:** Freeform VR knife swings, 1st-person gun melee, pushing Havok props & smashing breakables, off-hand prop grabbing/throwing, and disabled Sheva bumping.
- **IK, Play Modes & Controls:** 1:1 arm reach & squat knee IK, `STAGE` roomscale & OVRAS Space Turn support, Quest & Steam Frame controller layouts, world-locked VR menu with ray pointer, 3rd person action toggles, fixed cutscenes, plus **VR 1st Person / Alpha VR 3rd Person with head aiming/ Flat Vanilla 2D Theatre** modes.
- **Visual & Crash Fixes:** Flicker & shadow culling fixes, heat haze removal, GPU occlusion lighting, works at any refresh rate, and crash fixes.

## Known Limitations (WIP)
- Tested primarily on **Chris (single-player)** — Sheva (left-handed) and online co-op are untested. Still lots of bugs to iron out. 
- **VR Third-Person** is early alpha; untested weapons and recent tweaks may have rough edges.
.

## Build & Credits
Build `RE5VR/RE5VR.sln` and `RE5VR/addon/RE5VR_DgVoodooAddon.vcxproj` in Visual Studio as **Release | Win32** (`RE5VR_DIAGNOSTICS 0`).
Credits: [**SpreadTheBirb/ResidentEvil5VR**](https://github.com/SpreadTheBirb/ResidentEvil5VR), [**RE5Fix**](https://github.com/Lyall/RE5Fix), MinHook, Dear ImGui, OpenXR SDK, dgVoodoo2.
