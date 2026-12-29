#pragma once

#include <BulletDynamics/Dynamics/btRigidBody.h>

#include <algorithm>
#include <cmath>
#include <optional>

namespace hdt
{
	struct LengthLimitEnd
	{
		btVector3 position;
		btVector3 velocity;
		float inverseMass;  // 0 for an end that does not move
	};

	// @brief The end of a spring held at localPoint of a body. A body that spins moves that point too.
	inline LengthLimitEnd lengthLimitEnd(const btRigidBody& body, const btVector3& localPoint)
	{
		const btVector3 arm = body.getWorldTransform().getBasis() * localPoint;
		return { body.getWorldTransform().getOrigin() + arm, body.getVelocityInLocalPoint(arm), body.isStaticOrKinematicObject() ? 0.0f : body.getInvMass() };
	}

	struct LengthLimitChange
	{
		btVector3 offset;
		btVector3 velocityChange;
	};

	struct LengthLimitResult
	{
		LengthLimitChange a;
		LengthLimitChange b;
	};

	// @brief Brings two ends back within maxLength, split by inverse mass, and removes the speed that would pull them apart.
	// Nothing when they are within it already, neither can move, or maxLength is 0.
	inline std::optional<LengthLimitResult> limitLength(const LengthLimitEnd& a, const LengthLimitEnd& b, float maxLength)
	{
		const float inverseMassSum = a.inverseMass + b.inverseMass;
		const btVector3 delta = b.position - a.position;
		const float length = delta.length();
		if (inverseMassSum <= 0.0f || maxLength <= 0.0f || length <= maxLength) {
			return std::nullopt;
		}
		const btVector3 direction = delta / length;
		const btVector3 correction = direction * (length - maxLength);
		const btVector3 removed = direction * std::max((b.velocity - a.velocity).dot(direction), 0.0f);
		const float shareA = a.inverseMass / inverseMassSum;
		const float shareB = b.inverseMass / inverseMassSum;
		return LengthLimitResult{ { correction * shareA, removed * shareA }, { -correction * shareB, -removed * shareB } };
	}
}
