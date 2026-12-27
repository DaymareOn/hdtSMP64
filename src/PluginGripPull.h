#pragma once

#include <LinearMath/btVector3.h>

#include <algorithm>
#include <cmath>

namespace hdt
{
	struct GripPull
	{
		btVector3 velocityChange{ 0, 0, 0 };
		float share = 0.0f;  // share of maxPull in use, 0 to 1
		bool limited = false;
	};

	// @brief The velocity that takes a hold's target to where the caller wants it by the end of the frame.
	inline btVector3 gripTargetVelocity(const btVector3& wanted, const btVector3& target, float simulatedTime)
	{
		return (wanted - target) / simulatedTime;
	}

	// @brief One step of a critically damped spring between a held point and a moving target, solved implicitly so it is stable at any step.
	// Input too large to work with pulls nothing.
	// @param error From the held point to the target, both at the start of the step; taking the target's end position overshoots by a step.
	inline GripPull gripPull(const btVector3& error, const btVector3& velocity, const btVector3& targetVelocity, float stiffness, float maxPull, float dt)
	{
		GripPull pull;
		const float maxChange = maxPull * dt;
		if (!(maxChange > 0.0f)) {
			return pull;
		}
		const float response = 1.0f + 2.0f * std::sqrt(stiffness) * dt + stiffness * dt * dt;
		pull.velocityChange = targetVelocity - velocity + (velocity - targetVelocity + error * (stiffness * dt)) / response;
		const float change = pull.velocityChange.length();
		if (!std::isfinite(change)) {
			return {};
		}
		pull.share = std::min(1.0f, change / maxChange);
		pull.limited = change > maxChange;
		if (pull.limited) {
			pull.velocityChange *= maxChange / change;
		}
		return pull;
	}
}
