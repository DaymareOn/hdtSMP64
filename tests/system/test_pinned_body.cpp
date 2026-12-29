#include <doctest/doctest.h>

#include "PluginPinnedBody.h"

#include <BulletCollision/CollisionShapes/btSphereShape.h>

using namespace hdt;

TEST_CASE("a pinned body has no mass, is kinematic but not static, and gets its mass back")
{
	btSphereShape shape(1.0f);
	btRigidBody body(btRigidBody::btRigidBodyConstructionInfo(4.0f, nullptr, &shape, { 2, 4, 8 }));
	PinnedBody pinned;

	pinned.pin(body, 1.0f);
	CHECK(body.getInvMass() == 0.0f);
	CHECK(body.getInvInertiaTensorWorld()[0].length() == 0.0f);
	CHECK(body.isKinematicObject());
	CHECK_FALSE(body.isStaticObject());

	CHECK(pinned.unpin(body, 1.0f));
	CHECK(body.getInvMass() == doctest::Approx(0.25f));
	CHECK(body.getInvInertiaDiagLocal().x() == doctest::Approx(0.5f));
	CHECK(body.getInvInertiaTensorWorld()[2].z() == doctest::Approx(0.125f));
	CHECK_FALSE(body.isStaticOrKinematicObject());
}

TEST_CASE("a body scaled while it was pinned gets the mass and inertia of its new size")
{
	btSphereShape shape(1.0f);
	btRigidBody body(btRigidBody::btRigidBodyConstructionInfo(4.0f, nullptr, &shape, { 2, 4, 8 }));
	PinnedBody pinned;
	pinned.pin(body, 1.0f);
	CHECK(pinned.unpin(body, 2.0f));
	CHECK(body.getInvMass() == doctest::Approx(1.0f / 32.0f));
	CHECK(body.getInvInertiaDiagLocal().x() == doctest::Approx(1.0f / 64.0f));
}

TEST_CASE("a body that was not pinned is left alone")
{
	btSphereShape shape(1.0f);
	btRigidBody body(btRigidBody::btRigidBodyConstructionInfo(0.0f, nullptr, &shape));
	PinnedBody pinned;
	CHECK_FALSE(pinned.unpin(body, 1.0f));
	CHECK(body.isStaticObject());
}
