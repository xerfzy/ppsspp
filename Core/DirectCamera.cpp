#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <string>

#include "Common/CommonTypes.h"
#include "Core/DirectCamera.h"
#include "Core/ELF/ParamSFO.h"
#include "Core/MemMap.h"
#include "Core/System.h"

namespace {

struct GameCamera {
	const char *discID;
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

const GameCamera gameCameras[] = {
	// Call of Duty: Roads to Victory (US)
	{ "ULUS10218", 0x08BB8CB8, 0xC4, 0x8C, 0x08B0BB18, 0x178, 0x2E4, 0x18, 0x80, 0x08B2E384, 0x08B0177C, 0x08B217FC, 0.785398f },
};

struct Quat {
	float x, y, z, w;
};

std::mutex g_moveLock;
float g_yaw;
float g_pitch;
std::atomic<int> g_state;
int g_mismatchFrames;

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

DirectCameraState Update(const GameCamera &game, float yawMove, float pitchMove) {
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
	const GameCamera *game = nullptr;
	for (const GameCamera &candidate : gameCameras) {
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
	const DirectCameraState state = Update(*game, yaw, pitch);
	if (state != DirectCameraState::ACTIVE)
		DirectCamera_Reset();
	g_state = (int)state;
}
