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

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <string>

#include "Common/CommonTypes.h"
#include "Core/DirectCamera.h"
#include "Core/ELF/ParamSFO.h"
#include "Core/HLE/sceCtrl.h"
#include "Core/MemMap.h"
#include "Core/System.h"

namespace {

// Call of Duty: Roads to Victory. The view follows the orientation of the player's body.
struct BodyCamera {
	// The player's body: [[rootPtr] + bodyOffset]. Has its vtable at vtableOffset, which is used
	// to check that it's really there, and its orientation as a quaternion (x, y, z, w; z is up).
	u32 rootPtr;
	u32 bodyOffset;
	u32 vtableOffset;
	u32 vtable;
	u32 rotationOffset;
	// The movement controller: [body + moverOffset], pointing back at the body at moverBodyOffset.
	// It has its own copy of the rotation, which replaces the body's while walking.
	u32 moverOffset;
	u32 moverBodyOffset;
	u32 moverRotationOffset;
	u32 cameraRotation;  // What's actually shown. Written by the game each frame.
	u32 zoomScale;  // float, 1.0 normally and less when zoomed in.
	u32 pausedFlag;
	float maxPitch;
};

const BodyCamera roadsToVictoryUS = {
	0x08BB8CB8, 0xC4, 0x8C, 0x08B0BB18, 0x178, 0x2E4, 0x18, 0x80, 0x08B2E384, 0x08B0177C, 0x08B217FC, 0.785398f,
};

// Grand Theft Auto: Vice City Stories. The camera has angles of its own, and orbits the player
// or a vehicle except when aiming.
struct OrbitCamera {
	// The game's table of code for each camera mode, and what it has for walking. Used to check that
	// it's the version of the game that we know.
	u32 modeTable;
	u32 walkingCode;
	u32 camera;
	u32 gameTime;  // In milliseconds. Stops when paused.
	u32 player;  // Pointer to the player.
	// In the player.
	u32 lockedTargetOffset;  // Pointer to who's being aimed at.
	// Free aim points at an invisible object, which the game puts at what's hit.
	u32 freeAimFlagOffset;  // Byte, set if & 8.
	u32 freeAimObjectOffset;  // Pointer.
	u32 headingOffset;  // Which way to turn towards. 0 is north, and it goes counterclockwise.
	u32 positionOffset;  // In any object.
};

const OrbitCamera viceCityStoriesUS = {
	0x08B7ED88, 0x0899BDF0, 0x08BC7E30, 0x08BB3B4C, 0x08BDE4B0, 0x81C, 0xCBE, 0xCE8, 0x8D4, 0x30,
};

struct Vec3 {
	float x, y, z;
};

struct Quat {
	float x, y, z, w;
};

std::mutex g_moveLock;
float g_yaw;
float g_pitch;
std::atomic<int> g_state;
int g_mismatchFrames;
u32 g_lastGameTime;
int g_sameTimeFrames;
// Where the view is, or where the player's aiming. In the same form as the camera's angles.
float g_viewYaw;
float g_viewPitch;
bool g_aimDragged;  // Aiming along the angles above.
// For switching to free aim.
float g_aimMove;
bool g_aimPressed;
int g_aimPressFrames;  // Counts up from when it was pressed.

bool ReadQuat(u32 addr, Quat *q) {
	if (!Memory::IsValid4AlignedRange(addr, 16))
		return false;
	q->x = Memory::ReadUnchecked_Float(addr);
	q->y = Memory::ReadUnchecked_Float(addr + 4);
	q->z = Memory::ReadUnchecked_Float(addr + 8);
	q->w = Memory::ReadUnchecked_Float(addr + 12);
	const float lenSq = q->x * q->x + q->y * q->y + q->z * q->z + q->w * q->w;
	// Also false for NaN.
	return lenSq > 0.98f && lenSq < 1.02f;
}

void WriteQuat(u32 addr, const Quat &q) {
	Memory::WriteUnchecked_Float(q.x, addr);
	Memory::WriteUnchecked_Float(q.y, addr + 4);
	Memory::WriteUnchecked_Float(q.z, addr + 8);
	Memory::WriteUnchecked_Float(q.w, addr + 12);
}

DirectCameraState UpdateBody(const BodyCamera &game, float yawMove, float pitchMove) {
	if (!Memory::IsValid4AlignedAddress(game.rootPtr) || !Memory::IsValid4AlignedAddress(game.pausedFlag))
		return DirectCameraState::BLOCKED;
	if (Memory::ReadUnchecked_U32(game.pausedFlag) != 0)
		return DirectCameraState::BLOCKED;
	const u32 root = Memory::ReadUnchecked_U32(game.rootPtr);
	if (!Memory::IsValid4AlignedAddress(root + game.bodyOffset))
		return DirectCameraState::BLOCKED;
	const u32 body = Memory::ReadUnchecked_U32(root + game.bodyOffset);
	if (!Memory::IsValid4AlignedAddress(body + game.vtableOffset) || Memory::ReadUnchecked_U32(body + game.vtableOffset) != game.vtable)
		return DirectCameraState::BLOCKED;

	Quat q, shown;
	const u32 rotation = body + game.rotationOffset;
	if (!ReadQuat(rotation, &q) || !ReadQuat(game.cameraRotation, &shown))
		return DirectCameraState::BLOCKED;

	// The view normally stays within a few degrees of the body, plus a frame of lag. If it's far off
	// for a while, it's not the body that we're looking from.
	const float dot = fabsf(q.x * shown.x + q.y * shown.y + q.z * shown.z + q.w * shown.w);
	g_mismatchFrames = dot < 0.985f ? g_mismatchFrames + 1 : 0;  // About 20 degrees.
	if (g_mismatchFrames > 15)
		return DirectCameraState::NOT_PLAYER;

	// The body should only have yaw and pitch. If it's rolled, it's not under normal control.
	if (fabsf(q.x * q.z - q.y * q.w) > 0.05f)
		return DirectCameraState::BLOCKED;

	if (yawMove == 0.0f && pitchMove == 0.0f)
		return DirectCameraState::ACTIVE;

	float zoom = Memory::IsValid4AlignedAddress(game.zoomScale) ? Memory::ReadUnchecked_Float(game.zoomScale) : 1.0f;
	if (!(zoom > 0.02f && zoom <= 1.0f))
		zoom = 1.0f;

	const float yaw = 2.0f * atan2f(q.z, q.w) - yawMove * zoom;
	const float oldPitch = asinf(std::clamp(2.0f * (q.w * q.x + q.y * q.z), -1.0f, 1.0f));
	const float pitch = std::clamp(oldPitch + pitchMove * zoom, -game.maxPitch, game.maxPitch);

	const float sz = sinf(yaw * 0.5f), cz = cosf(yaw * 0.5f);
	const float sx = sinf(pitch * 0.5f), cx = cosf(pitch * 0.5f);
	const Quat turned{ cz * sx, sz * sx, sz * cx, cz * cx };
	WriteQuat(rotation, turned);
	if (Memory::IsValid4AlignedAddress(body + game.moverOffset)) {
		const u32 mover = Memory::ReadUnchecked_U32(body + game.moverOffset);
		if (Memory::IsValid4AlignedAddress(mover + game.moverBodyOffset) &&
			Memory::ReadUnchecked_U32(mover + game.moverBodyOffset) == body &&
			Memory::IsValid4AlignedRange(mover + game.moverRotationOffset, 16)) {
			WriteQuat(mover + game.moverRotationOffset, turned);
		}
	}
	return DirectCameraState::ACTIVE;
}

bool ReadVec3(u32 addr, Vec3 *v) {
	if (!Memory::IsValid4AlignedRange(addr, 12))
		return false;
	v->x = Memory::ReadUnchecked_Float(addr);
	v->y = Memory::ReadUnchecked_Float(addr + 4);
	v->z = Memory::ReadUnchecked_Float(addr + 8);
	return std::isfinite(v->x) && std::isfinite(v->y) && std::isfinite(v->z);
}

// Moves the camera at addr around the pivot that it looks at.
void Orbit(u32 addr, const Vec3 &pivot, float yawMove, float pitchMove, float maxPitch) {
	Vec3 pos;
	if (!ReadVec3(addr, &pos))
		return;
	const float dx = pivot.x - pos.x, dy = pivot.y - pos.y, dz = pivot.z - pos.z;
	const float dist = sqrtf(dx * dx + dy * dy + dz * dz);
	if (dist < 0.01f || dist > 100.0f)
		return;
	const float yaw = atan2f(dy, dx) - yawMove;
	const float pitch = std::clamp(asinf(std::clamp(dz / dist, -1.0f, 1.0f)) + pitchMove, -maxPitch, maxPitch);
	Memory::WriteUnchecked_Float(pivot.x - dist * cosf(yaw) * cosf(pitch), addr);
	Memory::WriteUnchecked_Float(pivot.y - dist * sinf(yaw) * cosf(pitch), addr + 4);
	Memory::WriteUnchecked_Float(pivot.z - dist * sinf(pitch), addr + 8);
}

DirectCameraState UpdateOrbit(const OrbitCamera &game, float yawMove, float pitchMove) {
	enum {
		MODE_WALKING = 4,
		MODE_SNIPER = 7,
		MODE_ROCKET = 8,
		MODE_AIMING = 11,
		MODE_VEHICLE = 18,
	};
	const float maxPitch = 1.3f;

	if (!Memory::IsValid4AlignedRange(game.modeTable, MODE_WALKING * 4) ||
		Memory::ReadUnchecked_U32(game.modeTable + (MODE_WALKING - 1) * 4) != game.walkingCode)
		return DirectCameraState::BLOCKED;
	if (!Memory::IsValid4AlignedRange(game.camera, 0x530) || !Memory::IsValid4AlignedAddress(game.gameTime))
		return DirectCameraState::BLOCKED;

	const u32 gameTime = Memory::ReadUnchecked_U32(game.gameTime);
	g_sameTimeFrames = gameTime == g_lastGameTime ? g_sameTimeFrames + 1 : 0;
	g_lastGameTime = gameTime;
	if (g_sameTimeFrames > 1)
		return DirectCameraState::BLOCKED;

	// There are two of these, to blend between.
	const u32 cam = game.camera + 0x70 + (Memory::ReadUnchecked_U8(game.camera + 0x50) & 1) * 0x260;
	const u32 pitchAddr = cam + 0x78;
	const u32 yawAddr = cam + 0x7C;
	const int mode = Memory::ReadUnchecked_U16(cam);
	const float oldPitch = Memory::ReadUnchecked_Float(pitchAddr);
	const float oldYaw = Memory::ReadUnchecked_Float(yawAddr);
	const float fov = Memory::ReadUnchecked_Float(cam + 0x128);
	// Also false for NaN.
	if (!(fabsf(oldPitch) < 3.2f && fabsf(oldYaw) < 10.0f && fov > 1.0f && fov < 150.0f))
		return DirectCameraState::BLOCKED;

	const bool orbits = mode == MODE_WALKING || mode == MODE_VEHICLE;
	if (!orbits && mode != MODE_SNIPER && mode != MODE_ROCKET && mode != MODE_AIMING)
		return DirectCameraState::BLOCKED;

	const u32 player = Memory::IsValid4AlignedAddress(game.player) ? Memory::ReadUnchecked_U32(game.player) : 0;
	const bool freeAim = mode == MODE_AIMING && Memory::IsValidAddress(player + game.freeAimFlagOffset) &&
		(Memory::ReadUnchecked_U8(player + game.freeAimFlagOffset) & 8) != 0;
	const bool aimHeld = (__CtrlPeekButtons() & CTRL_RTRIGGER) != 0;

	const float zoom = std::min(fov / 70.0f, 1.0f);
	yawMove *= zoom;
	pitchMove *= zoom;
	bool moved = yawMove != 0.0f || pitchMove != 0.0f;

	if (g_aimPressed && ++g_aimPressFrames == 3)
		__CtrlUpdateButtons(0, CTRL_DOWN);
	if (!aimHeld) {
		if (g_aimPressed && g_aimPressFrames < 3)
			__CtrlUpdateButtons(0, CTRL_DOWN);
		g_aimPressed = false;
		g_aimMove = 0.0f;
	} else if (!freeAim && !g_aimPressed && (mode == MODE_WALKING || mode == MODE_AIMING)) {
		// The game only aims at targets it picks, unless you press down while aiming. Do that when dragging.
		g_aimMove += fabsf(yawMove) + fabsf(pitchMove);
		if (g_aimMove > 0.05f) {
			__CtrlUpdateButtons(CTRL_DOWN, 0);
			g_aimPressed = true;
			g_aimPressFrames = 0;
		}
	}

	if (freeAim) {
		if (!g_aimDragged && !g_aimPressed) {
			if (!moved)
				return DirectCameraState::ACTIVE;
			g_viewYaw = oldYaw;
			g_viewPitch = oldPitch;
		}
		// Keep the direction from here on, instead of changing where the game has it. That can be off a
		// little if there's something in the way, which would add up. It's also moved by the stick.
		g_aimDragged = true;
		g_viewYaw = remainderf(g_viewYaw - yawMove, 2.0f * (float)M_PI);
		// The same limits as in the game, 20 degrees down and 40 up.
		g_viewPitch = std::clamp(g_viewPitch + pitchMove, -0.349f, 0.698f);
		Vec3 pivot, aim;
		const u32 object = Memory::IsValid4AlignedAddress(player + game.freeAimObjectOffset) ?
			Memory::ReadUnchecked_U32(player + game.freeAimObjectOffset) + game.positionOffset : 0;
		if (ReadVec3(cam + 0x30, &pivot) && ReadVec3(object, &aim)) {
			// The gun is to the side of the camera, so shots only hit what's under the crosshair if this is at
			// the same distance. After shooting, the game pulls it in to what's in front of it, but never
			// pushes it out. So keep its distance, but always try a little farther.
			const float dx = aim.x - pivot.x, dy = aim.y - pivot.y, dz = aim.z - pivot.z;
			const float dist = std::clamp(sqrtf(dx * dx + dy * dy + dz * dz) * 1.1f, 1.0f, 30.0f);
			Memory::WriteUnchecked_Float(pivot.x - dist * cosf(g_viewYaw) * cosf(g_viewPitch), object);
			Memory::WriteUnchecked_Float(pivot.y - dist * sinf(g_viewYaw) * cosf(g_viewPitch), object + 4);
			Memory::WriteUnchecked_Float(pivot.z + dist * sinf(g_viewPitch), object + 8);
		}
		Memory::WriteUnchecked_Float(g_viewYaw, yawAddr);
		Memory::WriteUnchecked_Float(g_viewPitch, pitchAddr);
		// With one-handed guns, only the arm would turn. (The angles are of the opposite direction, from east.)
		if (Memory::IsValid4AlignedAddress(player + game.headingOffset))
			Memory::WriteUnchecked_Float(remainderf(g_viewYaw + 0.5f * (float)M_PI, 2.0f * (float)M_PI), player + game.headingOffset);
		return DirectCameraState::ACTIVE;
	}

	if (g_aimDragged && mode == MODE_WALKING) {
		// Done aiming. The game goes back to looking from behind the player, but stay in the same direction.
		yawMove += remainderf(oldYaw - g_viewYaw, 2.0f * (float)M_PI);
		pitchMove += g_viewPitch - oldPitch;
		moved = true;
	}
	g_aimDragged = false;
	g_viewYaw = oldYaw - yawMove;
	g_viewPitch = std::clamp(oldPitch + pitchMove, -maxPitch, maxPitch);
	if (!moved)
		return DirectCameraState::ACTIVE;
	if (mode == MODE_AIMING) {
		// The view stays on the target. If there's no free aim, like without a gun, let go of the target.
		const u32 target = player + game.lockedTargetOffset;
		if ((!aimHeld || (g_aimPressed && g_aimPressFrames > 10)) && Memory::IsValid4AlignedAddress(target))
			Memory::WriteUnchecked_U32(0, target);
		return DirectCameraState::ACTIVE;
	}
	Memory::WriteUnchecked_Float(g_viewYaw, yawAddr);
	Memory::WriteUnchecked_Float(g_viewPitch, pitchAddr);
	Vec3 pivot;
	if (orbits && ReadVec3(cam + 0x190, &pivot)) {
		// The angles get pulled back to where these positions are.
		Orbit(cam + 0x210, pivot, yawMove, pitchMove, maxPitch);
		Orbit(cam + 0x220, pivot, yawMove, pitchMove, maxPitch);
	}
	return DirectCameraState::ACTIVE;
}

struct Game {
	const char *discID;
	DirectCameraState (*update)(float yawMove, float pitchMove);
};

const Game games[] = {
	{ "ULUS10218", [](float yaw, float pitch) { return UpdateBody(roadsToVictoryUS, yaw, pitch); } },
	{ "ULUS10160", [](float yaw, float pitch) { return UpdateOrbit(viceCityStoriesUS, yaw, pitch); } },
};

// Touch events don't line up with frames. Spending most of the movement now and the rest in the next
// frames evens that out, for less than half a frame of lag.
float TakeSmoothed(float &pending) {
	const float take = fabsf(pending) < 0.0005f ? pending : pending * 0.7f;
	pending -= take;
	return take;
}

}  // namespace

void DirectCamera_Move(float yaw, float pitch) {
	std::lock_guard<std::mutex> guard(g_moveLock);
	// Limited in case the game stops reading the controls for a while.
	g_yaw = std::clamp(g_yaw + yaw, -1.5f, 1.5f);
	g_pitch = std::clamp(g_pitch + pitch, -1.5f, 1.5f);
}

void DirectCamera_Reset() {
	std::lock_guard<std::mutex> guard(g_moveLock);
	g_yaw = 0.0f;
	g_pitch = 0.0f;
}

DirectCameraState DirectCamera_GetState() {
	return (DirectCameraState)g_state.load();
}

void DirectCamera_OnPadRead() {
	const std::string discID = g_paramSFO.GetDiscID();
	const Game *game = nullptr;
	for (const Game &candidate : games) {
		if (discID == candidate.discID)
			game = &candidate;
	}
	if (!game) {
		g_state = (int)DirectCameraState::UNSUPPORTED;
		return;
	}

	float yaw, pitch;
	{
		std::lock_guard<std::mutex> guard(g_moveLock);
		yaw = TakeSmoothed(g_yaw);
		pitch = TakeSmoothed(g_pitch);
	}
	const DirectCameraState state = game->update(yaw, pitch);
	if (state != DirectCameraState::ACTIVE)
		DirectCamera_Reset();
	g_state = (int)state;
}
