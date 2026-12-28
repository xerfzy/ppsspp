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
