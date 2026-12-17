#pragma once

// RE5's colour filter (the yellow/sepia grade) on/off, from the in-game menu.
// Default: on, as the game ships. See filter_patch.cpp. Call Install once the
// game's code is unpacked, and OnEndScene once a frame for the hotkey.
void FilterPatch_Install();
void FilterPatch_OnEndScene();

// False if the game's bytes did not match (a different exe) - option greyed out.
bool FilterPatch_IsAvailable();
bool FilterPatch_IsFilterRemoved();
void FilterPatch_SetFilterRemoved(bool removed);

// RE5's heat haze / mirage / desert volume-noise shimmer passes on/off.
// Default: removed (off in VR, where screen-space refraction causes double-vision ghosting).
bool FilterPatch_IsHazeAvailable();
bool FilterPatch_IsHazeRemoved();
void FilterPatch_SetHazeRemoved(bool removed);

// Pre-rendered movie playback (uMovie::draw) and in-engine cutscene letterbox bars (uCinemaScope::draw).
bool FilterPatch_IsMoviePlaying();
bool FilterPatch_IsCinemaScopeActive();
