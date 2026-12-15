#pragma once

#include "PluginVector.h"

#include <algorithm>
#include <optional>

namespace hdt
{
	struct SegmentParameters
	{
		float s;  // along the first segment, 0 to 1
		float t;  // along the second segment, 0 to 1
	};

	// @brief Where two segments come closest. Either may have no length.
	inline SegmentParameters closestOnSegments(const btVector3& a1, const btVector3& b1, const btVector3& a2, const btVector3& b2)
	{
		const btVector3 d1 = b1 - a1;
		const btVector3 d2 = b2 - a2;
		const btVector3 r = a1 - a2;
		const float length1 = d1.length2();
		const float length2 = d2.length2();
		const float along1 = d1.dot(r);
		const float along2 = d2.dot(r);
		const auto onFirst = [&](float t) {
			return length1 > kMinVectorLength2 ? std::clamp((d1.dot(d2) * t - along1) / length1, 0.0f, 1.0f) : 0.0f;
		};
		if (length2 <= kMinVectorLength2) {
			return { onFirst(0.0f), 0.0f };
		}
		const float across = d1.dot(d2);
		const float denominator = length1 * length2 - across * across;
		const float s = denominator > kMinVectorLength2 ? std::clamp((across * along2 - along1 * length2) / denominator, 0.0f, 1.0f) : 0.0f;
		const float t = (across * s + along2) / length2;
		if (t < 0.0f || t > 1.0f) {
			const float end = std::clamp(t, 0.0f, 1.0f);
			return { onFirst(end), end };
		}
		return { s, t };
	}

	struct SegmentShares
	{
		float a;
		float b;
	};

	// @brief How far each end must move for the point at t to move by one unit, split by inverse mass. An end that would have to
	// move much farther than the point, because the point is next to a fixed end, is held back. Nothing when neither end can move.
	inline std::optional<SegmentShares> shareSegmentPush(float t, float inverseMassA, float inverseMassB)
	{
		constexpr float kMaxShare = 4.0f;
		const float a = (1.0f - t) * inverseMassA;
		const float b = t * inverseMassB;
		const float moved = (1.0f - t) * a + t * b;
		if (moved <= 0.0f) {
			return std::nullopt;
		}
		return SegmentShares{ std::min(a / moved, kMaxShare), std::min(b / moved, kMaxShare) };
	}
}
