#pragma once

// The substeps one physics frame runs. SkinnedMeshWorld::stepSimulation steps the world through it, and code that must
// predict where a body will be at the end of the frame (the translation lock) walks the same schedule, so the two can
// never disagree on how many substeps a frame has or how long each one is. Game-independent and Bullet-free, so the
// schedule is tested headlessly (tests/validator/test_substep_schedule.cpp).

namespace hdt
{
	/// The shortest step the world takes: a remainder at or below it is dropped rather than simulated.
	constexpr float kMinSubstepPeriod = 1.0f / 300.0f;

	/// Calls `step(dt)` once per substep of a frame that must simulate `remaining` seconds at the fixed `tick`: one call
	/// with `tick` while more than a tick is left (subtracting in float, as the world always has, so the step count at a
	/// frame boundary stays the same), then one call with what is left if it exceeds kMinSubstepPeriod. A `tick` that is
	/// not positive gives no step instead of an endless loop; a NaN `tick` gives no step either.
	template <class StepFn>
	void forEachSubstep(float remaining, float tick, StepFn&& step)
	{
		if (!(tick > 0.0f))
			return;

		while (remaining > tick) {
			step(tick);
			remaining -= tick;
		}

		if (remaining > kMinSubstepPeriod)
			step(remaining);
	}
}
