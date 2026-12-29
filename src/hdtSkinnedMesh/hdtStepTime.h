#pragma once

namespace hdt
{
	// Bullet is not stepped by less than a 300 Hz frame; review this when the game allows 300 Hz and more.
	inline constexpr float kMinStepTime = 1.0f / 300.0f;

	// @brief How much of a frame stepSimulation simulates: all of it, less a last step too short to run.
	inline float simulatedTime(float frameTime, float tick)
	{
		float rest = frameTime;
		while (rest > tick) {
			rest -= tick;
		}
		return rest > kMinStepTime ? frameTime : frameTime - rest;
	}
}
