#pragma once

// Pure Bullet-only core of the DynamicHDT.LockTranslation Papyrus function: what a lock does to a bone's rigid body
// when it is set, and what it does to it on every frame. Deliberately free of any game / CommonLibSSE types so the logic
// is unit-tested headlessly against real btRigidBody objects stepped through SkinnedMeshWorld's substep schedule
// (see tests/validator/test_translation_lock.cpp).
//
// The lock pins the bone's NODE (the point the mesh follows), not the rigid body's centre of mass: on each locked world
// axis the node is driven to the position the skeleton gives it, the place a kinematic bone would be. Free axes and
// rotation stay under physics, so the bone still jiggles and turns.

#include "hdtSubstepSchedule.h"

#include <btBulletDynamicsCommon.h>

namespace hdt
{
	/// Which world axes of a bone's translation a script locked. All false means no lock.
	struct TranslationLockAxes
	{
		bool x = false;
		bool y = false;
		bool z = false;

		bool any() const { return x || y || z; }
		bool locked(int axis) const { return axis == 0 ? x : (axis == 1 ? y : z); }
		bool operator==(const TranslationLockAxes&) const = default;
	};

	/// Translate a per-axis lock into Bullet's linear factor. A locked axis maps to 0 and an unlocked axis to 1:
	/// setLinearFactor scales the body's inverse mass per axis, so a 0 removes all linear response on that axis (gravity,
	/// wind, contacts and constraints can no longer accelerate it) while 1 is Bullet's normal default. The angular factor
	/// is never touched, so rotation / jiggle is unaffected — that is what makes a translation lock different from
	/// making the bone kinematic.
	inline btVector3 translationLockLinearFactor(TranslationLockAxes axes)
	{
		return btVector3(axes.x ? btScalar(0) : btScalar(1),
			axes.y ? btScalar(0) : btScalar(1),
			axes.z ? btScalar(0) : btScalar(1));
	}

	/// Set (or, with all axes false, remove) the lock on one bone, in three steps. (1) Set the linear factor from the
	/// axes. (2) Record the axes in `stored`, the bone's own record that driveTranslationLock reads every frame.
	/// (3) Zero the body's current linear velocity on each locked axis — a linear factor of 0 only blocks new velocity,
	/// Bullet still integrates whatever the body already carried — so the body does not coast before the next frame's
	/// drive. The scalar inverse mass is left untouched (only the per-axis vector inverse mass is scaled), so calling
	/// this again with all axes false restores normal translation exactly; the body then goes on with the velocity the
	/// last frame's drive gave it, the skeleton's own motion, as an unlocked bone would. On a kinematic body the factor
	/// and the record are kept and take effect once the body is made dynamic.
	inline void applyTranslationLock(btRigidBody& rig, TranslationLockAxes& stored, TranslationLockAxes requested)
	{
		rig.setLinearFactor(translationLockLinearFactor(requested));
		stored = requested;

		btVector3 linearVelocity = rig.getLinearVelocity();
		for (int axis = 0; axis < 3; ++axis) {
			if (requested.locked(axis))
				linearVelocity[axis] = btScalar(0);
		}
		rig.setLinearVelocity(linearVelocity);
		rig.setInterpolationLinearVelocity(linearVelocity);
	}

	/// Below this distance (in world units per unit of velocity) the velocity drive would need an absurd speed, or
	/// would divide by zero: linear damping 1 stops every velocity before it moves the body.
	constexpr btScalar kMinDampedTravel = btScalar(1e-6);

	/// The distance a body moving at unit linear velocity covers during one frame of `remaining` seconds, stepped at
	/// `tick` (forEachSubstep), under linear damping `linearDamping`. Each substep first damps the velocity
	/// (v *= (1 - d)^dt, as btRigidBody::applyDamping does) and then integrates it, so the result is
	/// Σ dtᵢ · Π_{j≤i} (1 - d)^dtⱼ over the substeps. Zero when the frame has no substep or the damping is 1.
	inline btScalar dampedTravel(float remaining, float tick, btScalar linearDamping)
	{
		const btScalar keptPerSecond = btScalar(1) - linearDamping;
		btScalar kept = 1;
		btScalar travel = 0;
		forEachSubstep(remaining, tick, [&](float dt) {
			kept *= btPow(keptPerSecond, dt);
			travel += dt * kept;
		});
		return travel;
	}

	/// The per-frame work of a translation lock on a dynamic body, called before the world steps the frame. It drives
	/// the node, the point at `rigToNode` in the body's frame, to `target` on each locked world axis by the end of the
	/// frame:
	///   node = (body transform · rigToNode).origin, r = node - centre of mass,
	///   spin = R(ω̂, |ω|·dampedTravel(remaining, tick, angular damping))·r - r, how far the body's own rotation carries
	///   the node this frame (Bullet turns the body about ω by |ω|·dt per substep, damping ω before each one),
	///   D = dampedTravel(remaining, tick, linear damping),
	///   v[a] = ((target - node)[a] - spin[a]) / D on each locked axis a; free axes keep their velocity.
	/// The linear factor 0 keeps every force and impulse off the locked axes, so this velocity, damped as D assumes,
	/// is the only thing that moves the centre of mass there. When D is under kMinDampedTravel (damping 1, or a frame
	/// too short to step) the body is instead moved by the same amount at once (world and interpolation transforms)
	/// and its velocity on the locked axes is zeroed: exact, at the cost of a jump the solver does not see. Returns
	/// true when it took that fallback.
	/// Limit: joints and contacts change ω during the frame, so a node away from the centre of mass (r ≠ 0) can miss
	/// the target by about |Δω|·|r|·T over a frame of T seconds; the next frame corrects it. Without such a change the
	/// drive is exact. A kinematic body, or a body with no locked axis, is left alone.
	inline bool driveTranslationLock(btRigidBody& rig, const btTransform& rigToNode, const btVector3& target,
		TranslationLockAxes axes, float remaining, float tick)
	{
		if (!axes.any() || rig.isStaticOrKinematicObject())
			return false;

		const btTransform& world = rig.getWorldTransform();
		const btVector3 node = (world * rigToNode).getOrigin();
		const btVector3 lever = node - world.getOrigin();

		// Where the bone's own rotation carries the node this frame: Bullet turns the body about ω by |ω|·dt per substep,
		// with ω damped before each substep like the linear velocity.
		const btVector3 omega = rig.getAngularVelocity();
		const btScalar spinAngle = omega.length() * dampedTravel(remaining, tick, rig.getAngularDamping());
		btVector3 spinShift(0, 0, 0);
		if (spinAngle > SIMD_EPSILON)
			spinShift = quatRotate(btQuaternion(omega.normalized(), spinAngle), lever) - lever;

		const btVector3 needed = (target - node) - spinShift;
		const btScalar travel = dampedTravel(remaining, tick, rig.getLinearDamping());

		btVector3 velocity = rig.getLinearVelocity();
		if (travel >= kMinDampedTravel) {
			for (int axis = 0; axis < 3; ++axis) {
				if (axes.locked(axis))
					velocity[axis] = needed[axis] / travel;
			}
			rig.setLinearVelocity(velocity);
			rig.setInterpolationLinearVelocity(velocity);
			return false;
		}

		btTransform moved = world;
		btVector3 origin = moved.getOrigin();
		for (int axis = 0; axis < 3; ++axis) {
			if (axes.locked(axis)) {
				origin[axis] += needed[axis];
				velocity[axis] = btScalar(0);
			}
		}
		moved.setOrigin(origin);
		rig.setWorldTransform(moved);
		rig.setInterpolationWorldTransform(moved);
		rig.setLinearVelocity(velocity);
		rig.setInterpolationLinearVelocity(velocity);
		return true;
	}
}
