#pragma once

#include "PluginSystemAPI.h"
#include "PluginVector.h"

#include <optional>

namespace hdt
{
	inline bool isUsable(const ForceField& field)
	{
		return field.radius > 0.0f && std::isfinite(field.radius) && std::isfinite(field.impulse) && finite(field.center) &&
		       std::isfinite(field.length) && field.length >= 0.0f && std::isfinite(field.falloffPower) &&
		       std::isfinite(field.maxSpeedDelta) && std::isfinite(field.maxSpeedAlongPush) &&
		       (field.shape == ForceFieldShape::Radial || (finite(field.axis) && toBt(field.axis).length2() >= kMinVectorLength2));
	}

	struct ForceFieldPush
	{
		btVector3 direction;  // unit length
		float weight;         // 0 to 1
	};

	// @brief How a usable field pushes a bone at position, or nothing when it does not reach it.
	inline std::optional<ForceFieldPush> forceFieldPush(const ForceField& field, const btVector3& position)
	{
		const btVector3 center = toBt(field.center);
		const btVector3 axis = field.shape == ForceFieldShape::Radial ? btVector3(0, 0, 0) : toBt(field.axis).normalized();
		const btVector3 toBone = position - center;
		float distance = toBone.length();
		btVector3 direction = axis;
		switch (field.shape) {
		case ForceFieldShape::Capsule:
			distance = distanceToSegment(position, center, center + axis * field.length);
			break;
		case ForceFieldShape::Vortex:
			direction = axis.cross(toBone);
			break;
		case ForceFieldShape::Radial:
			direction = toBone;
			break;
		default:
			break;
		}
		if (distance >= field.radius || direction.length2() < kMinVectorLength2) {
			return std::nullopt;
		}
		return ForceFieldPush{ direction.normalized(), std::pow(1.0f - distance / field.radius, std::max(field.falloffPower, 0.0f)) };
	}

	// @brief Speed to add along the push direction for a bone that already moves at speedAlong in that direction.
	inline float forceFieldSpeed(const ForceField& field, float weight, float totalWeight, float inverseMass, float speedAlong)
	{
		const float speed = field.impulse * (field.normalize ? weight / totalWeight : weight) * inverseMass;
		const float sign = speed < 0.0f ? -1.0f : 1.0f;
		float magnitude = std::fabs(speed);
		if (field.maxSpeedDelta > 0.0f) {
			magnitude = std::min(magnitude, field.maxSpeedDelta);
		}
		if (field.maxSpeedAlongPush > 0.0f) {
			magnitude = std::clamp(field.maxSpeedAlongPush - speedAlong * sign, 0.0f, magnitude);
		}
		return sign * magnitude;
	}
}
