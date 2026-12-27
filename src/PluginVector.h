#pragma once

#include "PluginTypes.h"

#include <LinearMath/btVector3.h>

#include <algorithm>
#include <cmath>

namespace hdt
{
	inline constexpr float kMinVectorLength2 = 1e-8f;  // squared game units; shorter vectors have no usable direction

	inline btVector3 toBt(const Vec3& v)
	{
		return { v.x, v.y, v.z };
	}

	inline Vec3 fromBt(const btVector3& v)
	{
		return { v.x(), v.y(), v.z() };
	}

	inline bool finite(const Vec3& v)
	{
		return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
	}

	inline float distanceToSegment(const btVector3& point, const btVector3& a, const btVector3& b)
	{
		const btVector3 ab = b - a;
		const float length2 = ab.length2();
		const float t = length2 > kMinVectorLength2 ? std::clamp((point - a).dot(ab) / length2, 0.0f, 1.0f) : 0.0f;
		return (point - (a + ab * t)).length();
	}
}
