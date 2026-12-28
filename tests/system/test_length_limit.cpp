#include <doctest/doctest.h>

#include "hdtSkinnedMesh/hdtLengthLimit.h"

#include <BulletCollision/CollisionShapes/btSphereShape.h>

using namespace hdt;

namespace
{
	const btVector3 kRest(0, 0, 0);
}

TEST_CASE("ends within the limit, or that cannot move, are left alone")
{
	CHECK_FALSE(limitLength({ { 0, 0, 0 }, kRest, 1 }, { { 10, 0, 0 }, kRest, 1 }, 10.0f));
	CHECK_FALSE(limitLength({ { 0, 0, 0 }, kRest, 0 }, { { 20, 0, 0 }, kRest, 0 }, 10.0f));
	CHECK_FALSE(limitLength({ { 0, 0, 0 }, kRest, 1 }, { { 20, 0, 0 }, kRest, 1 }, 0.0f));
}

TEST_CASE("a stretched pair is pulled back to the limit, the lighter end more")
{
	const auto r = limitLength({ { 0, 0, 0 }, kRest, 1 }, { { 18, 0, 0 }, kRest, 3 }, 10.0f);
	REQUIRE(r);
	CHECK(r->a.offset.x() == doctest::Approx(2.0f));
	CHECK(r->b.offset.x() == doctest::Approx(-6.0f));
}

TEST_CASE("a pinned end does not move and the other takes the whole correction")
{
	const auto r = limitLength({ { 0, 0, 0 }, kRest, 0 }, { { 0, 0, -15 }, { 0, 3, -4 }, 2 }, 10.0f);
	REQUIRE(r);
	CHECK(r->a.offset.length() == doctest::Approx(0.0f));
	CHECK(r->a.velocityChange.length() == doctest::Approx(0.0f));
	CHECK(r->b.offset.z() == doctest::Approx(5.0f));
	CHECK(r->b.velocityChange.z() == doctest::Approx(4.0f));
	CHECK(r->b.velocityChange.y() == doctest::Approx(0.0f));
}

TEST_CASE("only separating speed is removed, and momentum is kept")
{
	const LengthLimitEnd a{ { 0, 0, 0 }, { -2, 0, 0 }, 1 };
	const LengthLimitEnd b{ { 20, 0, 0 }, { 6, 1, 0 }, 3 };
	const auto r = limitLength(a, b, 10.0f);
	REQUIRE(r);
	const btVector3 velocityA = a.velocity + r->a.velocityChange;
	const btVector3 velocityB = b.velocity + r->b.velocityChange;
	CHECK((velocityB - velocityA).x() == doctest::Approx(0.0f));
	CHECK(velocityA.x() / a.inverseMass + velocityB.x() / b.inverseMass == doctest::Approx(0.0f).epsilon(1e-4));
	CHECK(velocityB.y() == doctest::Approx(1.0f));

	const auto closing = limitLength({ { 0, 0, 0 }, { 5, 0, 0 }, 1 }, { { 20, 0, 0 }, { -5, 0, 0 }, 1 }, 10.0f);
	REQUIRE(closing);
	CHECK(closing->a.velocityChange.length() == doctest::Approx(0.0f));
}

TEST_CASE("the speed a spinning body gives the end of its spring is removed")
{
	btSphereShape shape(1.0f);
	btRigidBody body(btRigidBody::btRigidBodyConstructionInfo(1.0f, nullptr, &shape, { 1, 1, 1 }));
	body.setWorldTransform(btTransform(btQuaternion::getIdentity(), { 12, -1, 0 }));
	body.setAngularVelocity({ 0, 0, -1 });
	const auto end = lengthLimitEnd(body, { 0, 1, 0 });
	CHECK((end.position - btVector3(12, 0, 0)).length() < 0.001f);
	CHECK((end.velocity - btVector3(1, 0, 0)).length() < 0.001f);

	const auto r = limitLength({ { 0, 0, 0 }, kRest, 0 }, end, 10.0f);
	REQUIRE(r);
	CHECK(r->b.velocityChange.x() == doctest::Approx(-1.0f));
}
