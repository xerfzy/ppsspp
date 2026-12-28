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

#include <algorithm>
#include <cmath>

// Turns finger movement into camera movement for games that only take buttons or a stick.
//
// Movement is added to a budget, which the output then spends: the total turn follows the total
// distance dragged, like on a trackpad, instead of how far the finger is from where it landed.
// One unit of budget is one full-deflection step of STEP_SECONDS.
class CameraDragAxis {
public:
	// Long enough for a game running at 30 fps to see every press, and every gap between them.
	static constexpr float STEP_SECONDS = 1.0f / 30.0f;
	// Limits how long the camera can keep turning after a fast flick.
	static constexpr float MAX_PENDING = 4.0f;
	// Spreads movement out a little, since touch events don't line up with frames.
	static constexpr float STICK_SMOOTH_SECONDS = 0.03f;

	void Add(float steps) {
		// Reversing direction should take effect at once.
		if (steps * pending_ < 0.0f)
			pending_ = 0.0f;
		pending_ = std::clamp(pending_ + steps, -MAX_PENDING, MAX_PENDING);
	}

	void Reset() {
		pending_ = 0.0f;
		stepLeft_ = 0.0f;
		direction_ = 0;
	}

	// Returns the direction to hold: -1, 0 or 1. Slow drags give short taps, fast ones a steady hold.
	int UpdateButtons(float dt) {
		stepLeft_ -= dt;
		// Tolerate timing jitter, or steps would often last a frame too long.
		if (stepLeft_ > 0.002f)
			return direction_;
		stepLeft_ = std::max(stepLeft_, -STEP_SECONDS * 0.5f) + STEP_SECONDS;
		direction_ = 0;
		if (std::fabs(pending_) >= 1.0f) {
			direction_ = pending_ > 0.0f ? 1 : -1;
			pending_ -= (float)direction_;
		}
		return direction_;
	}

	// Returns the stick deflection, -1 to 1, before any deadzone compensation.
	float UpdateStick(float dt) {
		if (dt <= 0.0f)
			return 0.0f;
		const float steps = dt / STEP_SECONDS;
		const float spend = pending_ * (1.0f - std::exp(-dt / STICK_SMOOTH_SECONDS));
		const float out = std::clamp(spend / steps, -1.0f, 1.0f);
		if (std::fabs(out) < 0.01f) {
			// Keep what's left, very slow drags have to add up to something.
			return 0.0f;
		}
		pending_ -= out * steps;
		return out;
	}

private:
	float pending_ = 0.0f;
	float stepLeft_ = 0.0f;
	int direction_ = 0;
};
