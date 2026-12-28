// Copyright (c) 2012- PPSSPP Project.

// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, version 2.0 or later versions.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License 2.0 for more details.

// A copy of the GPL 2.0 should have been included with the program.
// If not, see http://www.gnu.org/licenses/

// Official git repository and contact information can be found at
// https://github.com/hrydgard/ppsspp and http://www.ppsspp.org/.

#pragma once

// Turns the player's view directly in games where we know how it's stored in memory, instead of
// going through buttons or a stick. This gives 1:1 aiming, with no turn speed limit or deadzone.

enum class DirectCameraState : int {
	UNSUPPORTED = 0,  // Not a game we know. Use normal input.
	ACTIVE,  // Movement passed to DirectCamera_Move turns the view.
	BLOCKED,  // A known game, but it's paused or in a menu. Movement should be ignored.
	NOT_PLAYER,  // The view isn't from the player, like on the death screen. Movement should be ignored:
	             // buttons pressed here could pick something in a menu.
};

// Can be called from any thread. Positive is right and up. In radians, before scaling for zoom.
void DirectCamera_Move(float yaw, float pitch);
void DirectCamera_Reset();
DirectCameraState DirectCamera_GetState();

// Called when the game reads the controls. That's on its own thread and before it moves the player, so
// unlike at vblank, we can't end up in the middle of an update that would overwrite ours.
void DirectCamera_OnPadRead();
