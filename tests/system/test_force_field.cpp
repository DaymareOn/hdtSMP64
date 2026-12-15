#include <doctest/doctest.h>

#include "PluginForceField.h"

#include <limits>

using namespace hdt;

namespace
{
	ForceField field(ForceFieldShape shape)
	{
		ForceField f;
		f.shape = shape;
		f.axis = { 0, 0, 2 };
		f.radius = 10.0f;
		f.falloffPower = 1.0f;
		f.impulse = 8.0f;
		return f;
	}
}

TEST_CASE("a radial field pushes away from its center and fades with distance")
{
	const auto f = field(ForceFieldShape::Radial);
	const auto near = forceFieldPush(f, { 2.5f, 0, 0 });
	const auto far = forceFieldPush(f, { 0, 7.5f, 0 });
	REQUIRE(near);
	REQUIRE(far);
	CHECK(near->direction.x() == doctest::Approx(1.0f));
	CHECK(near->weight == doctest::Approx(0.75f));
	CHECK(far->direction.y() == doctest::Approx(1.0f));
	CHECK(far->weight == doctest::Approx(0.25f));
}

TEST_CASE("nothing is pushed at the radius or at a radial center")
{
	const auto f = field(ForceFieldShape::Radial);
	CHECK_FALSE(forceFieldPush(f, { 10, 0, 0 }));
	CHECK_FALSE(forceFieldPush(f, { 0, 0, 0 }));
}

TEST_CASE("a directional field pushes along its axis, even at the center")
{
	const auto push = forceFieldPush(field(ForceFieldShape::Directional), { 0, 0, 0 });
	REQUIRE(push);
	CHECK(push->direction.z() == doctest::Approx(1.0f));
	CHECK(push->weight == doctest::Approx(1.0f));
}

TEST_CASE("a vortex turns counter-clockwise seen from the tip of its axis")
{
	const auto push = forceFieldPush(field(ForceFieldShape::Vortex), { 5, 0, 0 });
	REQUIRE(push);
	CHECK(push->direction.y() == doctest::Approx(1.0f));
}

TEST_CASE("a capsule measures distance to its whole segment")
{
	auto f = field(ForceFieldShape::Capsule);
	f.length = 100.0f;
	const auto beside = forceFieldPush(f, { 5, 0, 60 });
	REQUIRE(beside);
	CHECK(beside->weight == doctest::Approx(0.5f));
	CHECK(beside->direction.z() == doctest::Approx(1.0f));
	CHECK_FALSE(forceFieldPush(f, { 0, 0, 111 }));
}

TEST_CASE("a normalized impulse is shared, otherwise each bone gets its weight")
{
	auto f = field(ForceFieldShape::Radial);
	CHECK(forceFieldSpeed(f, 0.5f, 2.0f, 0.5f, 0.0f) == doctest::Approx(1.0f));
	f.normalize = false;
	CHECK(forceFieldSpeed(f, 0.5f, 2.0f, 0.5f, 0.0f) == doctest::Approx(2.0f));
}

TEST_CASE("speed limits hold for a push and for a pull")
{
	for (const float sign : { 1.0f, -1.0f }) {
		auto f = field(ForceFieldShape::Radial);
		f.impulse = 100.0f * sign;
		f.maxSpeedDelta = 5.0f;
		CHECK(forceFieldSpeed(f, 1.0f, 1.0f, 1.0f, 0.0f) == doctest::Approx(5.0f * sign));
		f.maxSpeedAlongPush = 6.0f;
		CHECK(forceFieldSpeed(f, 1.0f, 1.0f, 1.0f, 4.0f * sign) == doctest::Approx(2.0f * sign));
		CHECK(forceFieldSpeed(f, 1.0f, 1.0f, 1.0f, 9.0f * sign) == doctest::Approx(0.0f));
	}
}

TEST_CASE("bad fields are refused")
{
	CHECK(isUsable(field(ForceFieldShape::Capsule)));
	auto f = field(ForceFieldShape::Radial);
	f.radius = 0.0f;
	CHECK_FALSE(isUsable(f));
	f = field(ForceFieldShape::Radial);
	f.center.x = std::numeric_limits<float>::quiet_NaN();
	CHECK_FALSE(isUsable(f));
	f = field(ForceFieldShape::Capsule);
	f.length = -1.0f;
	CHECK_FALSE(isUsable(f));
	f = field(ForceFieldShape::Directional);
	f.axis = {};
	CHECK_FALSE(isUsable(f));
	f.shape = ForceFieldShape::Radial;
	CHECK(isUsable(f));
	f.axis.x = std::numeric_limits<float>::quiet_NaN();
	CHECK(isUsable(f));
}
