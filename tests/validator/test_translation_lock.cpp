// Translation-lock tests -- the pure Bullet core of the DynamicHDT.LockTranslation Papyrus function. The first
// cases check what setting a lock does to a rigid body (linear factor, recorded axes, velocity on locked axes, mass).
// The others step a real Bullet world through the same substep schedule SkinnedMeshWorld uses and check the contract:
// the bone's NODE stays where the skeleton puts it on every locked world axis while free axes and rotation stay under
// physics, whatever the frame rate, the damping or the centre-of-mass offset.

#include "hdtBoneTranslationLock.h"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <memory>

namespace
{
	// A minimal dynamic rigid body for the setter tests. They only read/write the linear factor and velocity, so a null
	// collision shape and motion state with explicit unit inertia are enough -- nothing under test dereferences the
	// shape. Returned by value; btRigidBody is copyable and the ci only needs to outlive the constructor call.
	btRigidBody makeBody(btScalar mass)
	{
		btRigidBody::btRigidBodyConstructionInfo ci(mass, nullptr, nullptr, btVector3(1, 1, 1));
		return btRigidBody(ci);
	}

	constexpr hdt::TranslationLockAxes kAllAxes{ true, true, true };

	// A Bullet world stepped on SkinnedMeshWorld::stepSimulation's schedule: gravity once per frame, then the substeps
	// of hdt::forEachSubstep, then the forces cleared. Bullet's own predictUnconstraintMotion damps each dynamic body
	// before integrating it, as SkinnedMeshWorld's does, and bodies never fall asleep (SkinnedMeshWorld sets
	// DISABLE_DEACTIVATION when it adds a system), so a body that stopped cannot ignore the velocity it is given. It has
	// one body and no joints, contacts or wind: what the drive predicts (gravity, substeps, damping, rotation) is real
	// Bullet code here, and what joints do to ω during a frame is the drive's stated limit.
	struct SteppedWorld
	{
		struct World : btDiscreteDynamicsWorld
		{
			using btDiscreteDynamicsWorld::btDiscreteDynamicsWorld;

			void frame(float remaining, float tick)
			{
				applyGravity();
				hdt::forEachSubstep(remaining, tick, [this](float dt) { internalSingleStepSimulation(dt); });
				clearForces();
			}
		};

		btDefaultCollisionConfiguration config;
		btCollisionDispatcher dispatcher{ &config };
		btDbvtBroadphase broadphase;
		btSequentialImpulseConstraintSolver solver;
		World world{ &dispatcher, &broadphase, &solver, &config };
		btSphereShape shape{ 0.5f };
		std::unique_ptr<btRigidBody> bone;

		SteppedWorld() { world.setGravity(btVector3(0, 0, -9.8f)); }

		/// Takes the bone out of the world before the members are destroyed: Bullet's world must not keep a pointer to
		/// a body that no longer exists.
		~SteppedWorld()
		{
			if (bone)
				world.removeRigidBody(bone.get());
		}

		/// Adds the one bone, a dynamic 1 kg sphere at `position` that never falls asleep (as FSMP's bones never do),
		/// and returns it.
		btRigidBody& addBone(const btVector3& position)
		{
			btVector3 inertia;
			shape.calculateLocalInertia(1.0f, inertia);
			btRigidBody::btRigidBodyConstructionInfo ci(1.0f, nullptr, &shape, inertia);
			ci.m_startWorldTransform.setOrigin(position);
			bone = std::make_unique<btRigidBody>(ci);
			bone->setActivationState(DISABLE_DEACTIVATION);
			world.addRigidBody(bone.get());
			return *bone;
		}
	};

	btVector3 nodeOf(const btRigidBody& rig, const btTransform& rigToNode)
	{
		return (rig.getWorldTransform() * rigToNode).getOrigin();
	}

	// One game frame as SkyrimBone::readTransform and SkyrimPhysicsWorld::doUpdate2ndStep run it: the lock drive with
	// the skeleton's node position read before the step, then the step.
	bool runFrame(SteppedWorld& w, const btTransform& rigToNode, const btVector3& target, hdt::TranslationLockAxes axes,
		float remaining, float tick)
	{
		const bool fallback = hdt::driveTranslationLock(*w.bone, rigToNode, target, axes, remaining, tick);
		w.world.frame(remaining, tick);
		return fallback;
	}

	struct FrameTiming
	{
		float remaining;
		float tick;
	};

	// 60 FPS (one step), 30 FPS (two steps), 20 FPS (three), and a frame whose remainder is above the 1/300 s floor.
	constexpr FrameTiming kTimings[] = {
		{ 1.0f / 60.0f, 1.0f / 60.0f },
		{ 1.0f / 30.0f, 1.0f / 60.0f },
		{ 1.0f / 20.0f, 1.0f / 60.0f },
		{ 1.0f / 60.0f + 1.0f / 200.0f, 1.0f / 60.0f },
	};
}

TEST_CASE("translationLockLinearFactor maps locked axes to 0 and free axes to 1")
{
	CHECK(hdt::translationLockLinearFactor({ false, false, false }) == btVector3(1, 1, 1));
	CHECK(hdt::translationLockLinearFactor({ true, true, true }) == btVector3(0, 0, 0));
	CHECK(hdt::translationLockLinearFactor({ true, false, false }) == btVector3(0, 1, 1));
	CHECK(hdt::translationLockLinearFactor({ false, true, false }) == btVector3(1, 0, 1));
	CHECK(hdt::translationLockLinearFactor({ false, false, true }) == btVector3(1, 1, 0));
}

TEST_CASE("applyTranslationLock sets the linear factor and records the axes on the bone")
{
	btRigidBody rig = makeBody(1.0f);
	hdt::TranslationLockAxes stored;

	hdt::applyTranslationLock(rig, stored, { true, false, true });
	CHECK(rig.getLinearFactor() == btVector3(0, 1, 0));
	CHECK(stored == hdt::TranslationLockAxes{ true, false, true });
}

TEST_CASE("applyTranslationLock zeroes velocity only on locked axes")
{
	btRigidBody rig = makeBody(1.0f);
	hdt::TranslationLockAxes stored;
	rig.setLinearVelocity(btVector3(5, 6, 7));

	hdt::applyTranslationLock(rig, stored, { false, true, false });  // lock Y only

	CHECK(rig.getLinearVelocity() == btVector3(5, 0, 7));
	// The interpolation velocity is kept in sync so the render step doesn't reintroduce the drift.
	CHECK(rig.getInterpolationLinearVelocity() == btVector3(5, 0, 7));
}

TEST_CASE("a fully locked bone unlocks back to normal translation without losing mass")
{
	btRigidBody rig = makeBody(2.0f);
	hdt::TranslationLockAxes stored;
	const btScalar invMass = rig.getInvMass();  // 1 / 2
	REQUIRE(invMass == doctest::Approx(0.5f));

	hdt::applyTranslationLock(rig, stored, kAllAxes);
	CHECK(rig.getLinearFactor() == btVector3(0, 0, 0));
	CHECK(rig.getInvMass() == doctest::Approx(invMass));  // scalar inverse mass survives the lock

	hdt::applyTranslationLock(rig, stored, {});  // unlock every axis
	CHECK(rig.getLinearFactor() == btVector3(1, 1, 1));
	CHECK(rig.getInvMass() == doctest::Approx(invMass));  // and translation is fully restored
	CHECK_FALSE(stored.any());
}

TEST_CASE("locking a zero-mass (kinematic-style) body is harmless")
{
	btRigidBody rig = makeBody(0.0f);
	hdt::TranslationLockAxes stored;
	REQUIRE(rig.getInvMass() == doctest::Approx(0.0f));

	hdt::applyTranslationLock(rig, stored, kAllAxes);

	CHECK(rig.getLinearFactor() == btVector3(0, 0, 0));
	CHECK(rig.getInvMass() == doctest::Approx(0.0f));  // still massless, nothing corrupted
}

TEST_CASE("the locked node follows the skeleton as the actor walks, at every frame rate")
{
	// The skeleton moves the bone 0.1 units along X every frame (6 units over 60 frames) and bobs it along Z. A lock
	// that froze the bone in world space would leave the node where it was; the node must reach the skeleton's position
	// of each frame by the end of that frame.
	for (const auto& timing : kTimings) {
		CAPTURE(timing.remaining);
		SteppedWorld w;
		w.addBone(btVector3(0, 0, 0));
		const btTransform rigToNode = btTransform::getIdentity();
		hdt::TranslationLockAxes stored;
		hdt::applyTranslationLock(*w.bone, stored, kAllAxes);

		btScalar worst = 0;
		for (int frame = 1; frame <= 60; ++frame) {
			const btVector3 target(0.1f * frame, 0.0f, 0.2f * std::sin(0.3f * frame));
			runFrame(w, rigToNode, target, stored, timing.remaining, timing.tick);
			worst = std::max(worst, (nodeOf(*w.bone, rigToNode) - target).length());
		}
		CHECK(worst < 1e-3f);
		CHECK(nodeOf(*w.bone, rigToNode).x() == doctest::Approx(6.0f).epsilon(1e-3));
	}
}

TEST_CASE("the node, not the centre of mass, stays on the skeleton when the body has an offset and spins")
{
	// The node sits about 1 unit from the centre of mass and the bone spins: pinning the centre of mass would swing the
	// node around it by about |r| per radian. Slow and fast spins, without and with angular damping (which Bullet
	// applies before every substep, so it changes how far the node turns within the frame).
	struct Spin
	{
		btVector3 omega;
		btScalar angularDamping;
	};
	const Spin spins[] = { { btVector3(0.5f, 0.0f, 3.0f), 0.0f }, { btVector3(4.0f, 0.0f, 20.0f), 0.9f } };
	for (const auto& spin : spins) {
		CAPTURE(spin.angularDamping);
		for (const auto& timing : kTimings) {
			CAPTURE(timing.remaining);
			SteppedWorld w;
			w.addBone(btVector3(0, 0, 0));
			w.bone->setDamping(0, spin.angularDamping);
			const btTransform rigToNode(btQuaternion::getIdentity(), btVector3(0, 0.5f, 1.0f));
			w.bone->setAngularVelocity(spin.omega);
			hdt::TranslationLockAxes stored;
			hdt::applyTranslationLock(*w.bone, stored, kAllAxes);
			const btVector3 target = nodeOf(*w.bone, rigToNode);
			const btQuaternion startRotation = w.bone->getWorldTransform().getRotation();

			btScalar worst = 0;
			for (int frame = 1; frame <= 20; ++frame) {
				runFrame(w, rigToNode, target, stored, timing.remaining, timing.tick);
				worst = std::max(worst, (nodeOf(*w.bone, rigToNode) - target).length());
			}
			CHECK(worst < 1e-3f);
			// Rotation stays under physics: the bone kept spinning.
			CHECK(w.bone->getWorldTransform().getRotation().angleShortestPath(startRotation) > 0.1f);
		}
	}
}

TEST_CASE("a frame too short to step still puts the node on the skeleton")
{
	// Under 1/300 s the world runs no substep, so no velocity can move the body: the drive moves it directly.
	SteppedWorld w;
	w.addBone(btVector3(0, 0, 0));
	const btTransform rigToNode(btQuaternion::getIdentity(), btVector3(0, 0, 0.5f));
	hdt::TranslationLockAxes stored;
	hdt::applyTranslationLock(*w.bone, stored, kAllAxes);

	const btVector3 target(0.3f, -0.2f, 0.9f);
	CHECK(runFrame(w, rigToNode, target, stored, 1.0f / 400.0f, 1.0f / 60.0f));
	CHECK((nodeOf(*w.bone, rigToNode) - target).length() < 1e-5f);
}

TEST_CASE("a free axis still moves under physics while the locked axes hold")
{
	SteppedWorld w;
	w.addBone(btVector3(0, 0, 0));
	const btTransform rigToNode = btTransform::getIdentity();
	hdt::TranslationLockAxes stored;
	hdt::applyTranslationLock(*w.bone, stored, { true, true, false });  // Z, the gravity axis, stays free

	for (int frame = 1; frame <= 30; ++frame)
		runFrame(w, rigToNode, btVector3(0.05f * frame, -0.05f * frame, 0), stored, 1.0f / 60.0f, 1.0f / 60.0f);

	const btVector3 node = nodeOf(*w.bone, rigToNode);
	CHECK(node.x() == doctest::Approx(1.5f).epsilon(1e-3));
	CHECK(node.y() == doctest::Approx(-1.5f).epsilon(1e-3));
	CHECK(node.z() < -1.0f);  // half a second of free fall is about 1.2 units
}

TEST_CASE("linear damping does not keep the node from the skeleton, even damping 1")
{
	for (const btScalar damping : { btScalar(0.5), btScalar(0.95), btScalar(1) }) {
		CAPTURE(damping);
		for (const auto& timing : kTimings) {
			CAPTURE(timing.remaining);
			SteppedWorld w;
			w.addBone(btVector3(0, 0, 0));
			w.bone->setDamping(damping, 0);
			const btTransform rigToNode = btTransform::getIdentity();
			hdt::TranslationLockAxes stored;
			hdt::applyTranslationLock(*w.bone, stored, kAllAxes);

			btScalar worst = 0;
			bool tookFallback = false;
			for (int frame = 1; frame <= 30; ++frame) {
				const btVector3 target(0.1f * frame, 0.05f * frame, 0.0f);
				tookFallback |= runFrame(w, rigToNode, target, stored, timing.remaining, timing.tick);
				worst = std::max(worst, (nodeOf(*w.bone, rigToNode) - target).length());
			}
			CHECK(worst < 1e-3f);
			// Damping 1 stops every velocity before it moves the body: only the fallback can reach the target.
			CHECK(tookFallback == (damping == btScalar(1)));
		}
	}
}

TEST_CASE("the lock stays stable over 10 seconds of a moving skeleton and changing frame rates")
{
	SteppedWorld w;
	w.addBone(btVector3(0, 0, 0));
	w.bone->setDamping(0.3f, 0.2f);
	const btTransform rigToNode(btQuaternion::getIdentity(), btVector3(0, 0, 0.3f));
	w.bone->setAngularVelocity(btVector3(0, 0, 1.0f));
	hdt::TranslationLockAxes stored;
	hdt::applyTranslationLock(*w.bone, stored, kAllAxes);

	btScalar simulated = 0;
	btScalar worst = 0;
	for (int frame = 0; simulated < 10.0f; ++frame) {
		const auto& timing = kTimings[frame % 4];
		simulated += timing.remaining;
		const btVector3 target(std::sin(simulated) * 2.0f, std::cos(0.7f * simulated), 0.5f * simulated);
		runFrame(w, rigToNode, target, stored, timing.remaining, timing.tick);
		const btVector3 node = nodeOf(*w.bone, rigToNode);
		REQUIRE(std::isfinite(node.x()));
		REQUIRE(std::isfinite(node.y()));
		REQUIRE(std::isfinite(node.z()));
		worst = std::max(worst, (node - target).length());
	}
	CHECK(worst < 0.01f);
}

TEST_CASE("a kinematic bone keeps its lock and obeys it once made dynamic")
{
	SteppedWorld w;
	w.addBone(btVector3(0, 0, 0));
	const btTransform rigToNode = btTransform::getIdentity();

	// TogglePhysics(off): the bone becomes kinematic.
	w.bone->setCollisionFlags(w.bone->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
	hdt::TranslationLockAxes stored;
	hdt::applyTranslationLock(*w.bone, stored, kAllAxes);
	CHECK(stored == kAllAxes);

	w.bone->setLinearVelocity(btVector3(1, 2, 3));
	CHECK_FALSE(runFrame(w, rigToNode, btVector3(5, 5, 5), stored, 1.0f / 60.0f, 1.0f / 60.0f));
	CHECK(w.bone->getLinearVelocity() == btVector3(1, 2, 3));  // the drive leaves a kinematic bone alone

	// TogglePhysics(on): dynamic again, velocities wiped, the lock record unchanged.
	w.bone->setCollisionFlags(w.bone->getCollisionFlags() & ~btCollisionObject::CF_KINEMATIC_OBJECT);
	w.bone->setLinearVelocity(btVector3(0, 0, 0));
	REQUIRE(w.bone->getLinearFactor() == btVector3(0, 0, 0));

	btScalar worst = 0;
	for (int frame = 1; frame <= 30; ++frame) {
		const btVector3 target(0.1f * frame, 0.0f, 0.0f);
		runFrame(w, rigToNode, target, stored, 1.0f / 30.0f, 1.0f / 60.0f);
		worst = std::max(worst, (nodeOf(*w.bone, rigToNode) - target).length());
	}
	CHECK(worst < 1e-3f);
}
