// forEachSubstep tests: the substep schedule SkinnedMeshWorld::stepSimulation runs and the translation lock predicts.
// The schedule decides how many Bullet steps each frame takes, so the reference test compares it, step for step and bit
// for bit, with a copy of the loop stepSimulation ran before the schedule was shared.

#include "hdtSubstepSchedule.h"

#include <doctest/doctest.h>

#include <cmath>
#include <vector>

namespace
{
	std::vector<float> schedule(float remaining, float tick)
	{
		std::vector<float> steps;
		hdt::forEachSubstep(remaining, tick, [&](float dt) { steps.push_back(dt); });
		return steps;
	}

	// The loop of SkinnedMeshWorld::stepSimulation before it called forEachSubstep, unchanged but for recording the step
	// lengths instead of simulating them.
	std::vector<float> oldStepSimulationLoop(float remainingTimeStep, float fixedTimeStep)
	{
		std::vector<float> steps;
		while (remainingTimeStep > fixedTimeStep) {
			steps.push_back(fixedTimeStep);
			remainingTimeStep -= fixedTimeStep;
		}
		constexpr auto minPossiblePeriod = 1.0f / 300.0f;
		if (remainingTimeStep > minPossiblePeriod)
			steps.push_back(remainingTimeStep);
		return steps;
	}
}

TEST_CASE("a 30 FPS frame at the default 60 Hz tick is two 1/60 s steps")
{
	const auto steps = schedule(1.0f / 30.0f, 1.0f / 60.0f);
	REQUIRE(steps.size() == 2);
	CHECK(steps[0] == 1.0f / 60.0f);
	CHECK(steps[1] == doctest::Approx(1.0f / 60.0f));
}

TEST_CASE("a remainder at or below 1/300 s is dropped, and one above it is stepped")
{
	const float tick = 1.0f / 60.0f;

	CHECK(schedule(tick + 1.0f / 400.0f, tick).size() == 1);

	const auto steps = schedule(tick + 1.0f / 200.0f, tick);
	REQUIRE(steps.size() == 2);
	CHECK(steps[1] == doctest::Approx(1.0f / 200.0f));
}

TEST_CASE("a frame shorter than 1/300 s runs no step")
{
	CHECK(schedule(1.0f / 400.0f, 1.0f / 60.0f).empty());
}

TEST_CASE("a tick that is not positive gives no step instead of looping forever")
{
	CHECK(schedule(1.0f / 30.0f, 0.0f).empty());
	CHECK(schedule(1.0f / 30.0f, -1.0f / 60.0f).empty());
}

TEST_CASE("the schedule equals the loop stepSimulation ran before, over the frames the world produces")
{
	// SkyrimPhysicsWorld::doUpdate: tick = min(averageInterval, 1 / minFps) with min-fps in [1, 300], so any tick up to
	// 1 s, including ticks under 1/300 s when the average interval is short; remaining = min(accumulated, tick *
	// maxSubSteps) with maxSubSteps in [1, 60], and the accumulated time is any duration. Sweep ticks from 1/1000 s to
	// 1 s, and for each: every whole multiple k * tick for k = 1..60 and one float on each side of it, 1/300 s and one
	// float on each side, and durations spread from 0.1 ms to the 60-substep cap.
	int compared = 0;
	int mismatched = 0;
	for (float tick = 0.001f; tick <= 1.0f; tick *= 1.07f) {
		std::vector<float> durations;
		for (int k = 1; k <= 60; ++k) {
			const float multiple = tick * static_cast<float>(k);
			durations.insert(durations.end(), { std::nextafter(multiple, 0.0f), multiple, std::nextafter(multiple, 2.0f * multiple) });
		}
		durations.insert(durations.end(), { std::nextafter(hdt::kMinSubstepPeriod, 0.0f), hdt::kMinSubstepPeriod, std::nextafter(hdt::kMinSubstepPeriod, 1.0f) });
		for (float d = 0.0001f; d <= tick * 60.0f; d *= 1.13f)
			durations.push_back(d);

		for (const float remaining : durations) {
			if (oldStepSimulationLoop(remaining, tick) != schedule(remaining, tick)) {
				if (mismatched++ == 0)
					MESSAGE("first mismatch: remaining = " << remaining << ", tick = " << tick);
			}
			++compared;
		}
	}
	CHECK(mismatched == 0);
	CHECK(compared > 20000);
}
