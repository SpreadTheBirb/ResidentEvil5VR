#pragma once

#include <d3d9.h>

// Recognises the game's 2D/HUD shaders from their bytecode, from launch, so
// stereo can draw HUD, inventory, pause and most menus through the per-eye
// viewport path without anyone pressing K. See hud_shaders.cpp.

// Call once the game's device exists, before it loads its shaders.
void HudShaders_Install(IDirect3DDevice9* device);

// True if the vertex and pixel shaders currently bound are the HUD's.
bool HudShaders_IsHudDraw(IDirect3DDevice9* device);

// True if the bound vertex shader is the main 2D HUD / UI shader (0x18A5AA2B).
bool HudShaders_IsPure2dVs();

// True if the bound vertex shader is the shared laser-glow sprite VS (0x1D73ACCB).
bool HudShaders_IsLaserSpriteVs();

// True if the pixel shader currently bound is one of RE5's heat-haze / screen-refraction / DOF / distortion shaders.
bool HudShaders_IsHazeRefractDraw(IDirect3DDevice9* device);

// Hash of the currently bound haze/refraction pixel shader (0 when none is bound).
unsigned long HudShaders_GetBoundPsHash();

// For the menu's Status page: live HUD shaders recognised, and all shaders seen.
void HudShaders_GetCounts(int* hudVertexShaders, int* hudPixelShaders, unsigned* shadersSeen);
