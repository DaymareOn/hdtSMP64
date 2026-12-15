#pragma once

#include <LinearMath/btVector3.h>

#include <cmath>
#include <vector>

namespace hdt
{
	struct HangSpring
	{
		int a = -1;
		int b = -1;
		float maxLength = 0.0f;
	};

	// How far a bone can hang below the pin nearest to it along the springs; pin is -1 when nothing holds the bone.
	struct Hang
	{
		int pin = -1;
		float length = 0.0f;
	};

	inline std::vector<Hang> findHangs(const std::vector<bool>& pinned, const std::vector<HangSpring>& springs)
	{
		constexpr float kUnlimited = 1.0e6f;
		std::vector<Hang> hangs(pinned.size());
		for (std::size_t i = 0; i < pinned.size(); ++i) {
			hangs[i].pin = pinned[i] ? static_cast<int>(i) : -1;
		}
		const auto relax = [&](int from, int to, float length) {
			if (hangs[from].pin < 0 || (hangs[to].pin >= 0 && hangs[to].length <= hangs[from].length + length)) {
				return false;
			}
			hangs[to] = { hangs[from].pin, hangs[from].length + length };
			return true;
		};
		bool changed = true;
		while (changed) {
			changed = false;
			for (const auto& spring : springs) {
				if (std::isfinite(spring.maxLength) && spring.maxLength > 0.0f && spring.maxLength < kUnlimited) {
					changed |= relax(spring.a, spring.b, spring.maxLength);
					changed |= relax(spring.b, spring.a, spring.maxLength);
				}
			}
		}
		return hangs;
	}

	// A hem that reaches the ground is carried by it, so its weight no longer pulls it back under its pin: this slides it there.
	inline btVector3 slideToHang(const btVector3& position, const btVector3& rest, const btVector3& normal, float margin, float restClearance)
	{
		constexpr float kGroundNormalZ = 0.5f;
		constexpr float kHangStretch = 6.0f;
		constexpr float kSlidePerStep = 0.02f;
		if (normal.z() < kGroundNormalZ || restClearance > margin + kHangStretch) {
			return btVector3(0, 0, 0);
		}
		const btVector3 offset = rest - position;
		return (offset - normal * offset.dot(normal)) * kSlidePerStep;
	}
}
