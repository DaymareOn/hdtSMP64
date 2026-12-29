#include <doctest/doctest.h>

#include "PluginGripPull.h"
#include "hdtSkinnedMesh/hdtStepTime.h"

#include <algorithm>
#include <initializer_list>

namespace
{
	constexpr float kStiffness = 60000.0f;
	constexpr float kMaxPull = 100000.0f;

	struct FreePoint
	{
		btVector3 position{ 0, 0, 0 };
		btVector3 velocity{ 0, 0, 0 };
		btVector3 target{ 0, 0, 0 };

		hdt::GripPull step(const btVector3& targetVelocity, float dt, float stiffness = kStiffness)
		{
			const auto pull = hdt::gripPull(target - position, velocity, targetVelocity, stiffness, kMaxPull, dt);
			velocity += pull.velocityChange;
			position += velocity * dt;
			target += targetVelocity * dt;
			return pull;
		}
	};
}

TEST_CASE("a point on a resting target is left alone")
{
	const auto pull = hdt::gripPull({ 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, kStiffness, kMaxPull, 1.0f / 90.0f);
	CHECK(pull.velocityChange.length() == 0.0f);
	CHECK(pull.share == 0.0f);
	CHECK_FALSE(pull.limited);
}

TEST_CASE("a held point follows a moving hand without trailing or leading it")
{
	for (const float fps : { 45.0f, 60.0f, 90.0f, 144.0f }) {
		CAPTURE(fps);
		FreePoint point;
		const btVector3 hand(370, 0, 0);
		for (int i = 0; i < 200; ++i) {
			point.step(hand, 1.0f / fps);
		}
		CHECK((point.target - point.position).length() < 0.01f);
		CHECK((point.velocity - hand).length() < 0.1f);
	}
}

TEST_CASE("a held point keeps up when the frame's last step is too short to run")
{
	const float tick = 1.0f / 60.0f;
	const float frame = 0.019f;
	const float simulated = hdt::simulatedTime(frame, tick);
	REQUIRE(simulated < frame);
	FreePoint point;
	btVector3 hand(0, 0, 0);
	for (int i = 0; i < 200; ++i) {
		hand += btVector3(370, 0, 0) * frame;
		point.step(hdt::gripTargetVelocity(hand, point.target, simulated), simulated);
	}
	CHECK((hand - point.position).length() < 0.01f);
}

TEST_CASE("the simulated time leaves out only a last step too short to run")
{
	const float tick = 1.0f / 60.0f;
	CHECK(hdt::simulatedTime(0.003f, 0.004f) == 0.0f);
	CHECK(hdt::simulatedTime(tick, tick) == tick);
	CHECK(hdt::simulatedTime(0.030f, tick) == 0.030f);
	CHECK(hdt::simulatedTime(0.060f, tick) == 0.060f);
	CHECK(hdt::simulatedTime(0.051f, tick) == doctest::Approx(3 * tick));
	CHECK(hdt::simulatedTime(0.019f, tick) == doctest::Approx(tick));
}

TEST_CASE("a displaced point settles without overshoot at any step")
{
	for (const float dt : { 1.0f / 300.0f, 1.0f / 90.0f, 1.0f / 60.0f, 1.0f / 20.0f }) {
		for (const float stiffness : { 400.0f, 14400.0f, 60000.0f, 1000000.0f }) {
			CAPTURE(dt);
			CAPTURE(stiffness);
			FreePoint point;
			point.target = btVector3(1.0f, 0, 0);
			float farthest = 0.0f;
			for (int i = 0; i < 1000; ++i) {
				point.step({ 0, 0, 0 }, dt, stiffness);
				farthest = std::max(farthest, static_cast<float>(point.position.x()));
			}
			CHECK(farthest < 1.001f);
			CHECK(point.position.x() == doctest::Approx(1.0f).epsilon(0.001));
		}
	}
}

TEST_CASE("the pull is capped at maxPull and says so")
{
	const float dt = 1.0f / 60.0f;
	const auto pull = hdt::gripPull({ 0, 0, 1000 }, { 0, 0, 0 }, { 0, 0, 0 }, kStiffness, kMaxPull, dt);
	CHECK(pull.limited);
	CHECK(pull.share == 1.0f);
	CHECK(pull.velocityChange.length() == doctest::Approx(kMaxPull * dt));
	CHECK(pull.velocityChange.z() > 0.0f);
}

TEST_CASE("input too large to work with pulls nothing")
{
	const float dt = 1.0f / 60.0f;
	for (const auto& pull : { hdt::gripPull({ 1e36f, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, kStiffness, kMaxPull, dt),
			 hdt::gripPull({ 1000, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, 1e38f, kMaxPull, dt),
			 hdt::gripPull({ 0, 0, 0 }, { 0, 0, 0 }, { SIMD_INFINITY, 0, 0 }, kStiffness, kMaxPull, dt) }) {
		CHECK(pull.velocityChange.length() == 0.0f);
		CHECK_FALSE(pull.limited);
	}
}

TEST_CASE("a zero step pulls nothing")
{
	const auto pull = hdt::gripPull({ 5, 0, 0 }, { 1, 0, 0 }, { 0, 0, 0 }, kStiffness, kMaxPull, 0.0f);
	CHECK(pull.velocityChange.length() == 0.0f);
	CHECK_FALSE(pull.limited);
}
