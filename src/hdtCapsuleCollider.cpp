#include "hdtCapsuleCollider.h"

#include "PluginSizedStruct.h"
#include "PluginVector.h"
#include "hdtConvertNi.h"
#include "hdtSkinnedMesh/hdtSegmentPush.h"
#include "hdtSkyrimPhysicsWorld.h"

#include <algorithm>
#include <cmath>

namespace hdt
{
	namespace
	{
		constexpr std::size_t kMaxCapsules = 64;
		constexpr int kMaxSweepSamples = 64;
		constexpr float kMinStepTime = 0.0001f;
		constexpr float kMinScale = 0.0001f;
		// A node that moves farther than this in one step was teleported (a load, a fast travel): it left nothing to sweep.
		constexpr float kTeleportDistance = 500.0f;

		bool usable(const Vec3& a, const Vec3& b, float radius)
		{
			return finite(a) && finite(b) && std::isfinite(radius) && radius > 0.0f;
		}
	}

	CapsuleColliders& CapsuleColliders::instance()
	{
		static CapsuleColliders colliders;
		return colliders;
	}

	std::uint32_t CapsuleColliders::add(const CapsuleColliderDesc& callerDesc)
	{
		CapsuleColliderDesc desc;
		if (!readSized(callerDesc, desc) || !desc.node || !usable(desc.a, desc.b, desc.radius)) {
			return 0;
		}
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		if (m_capsules.size() >= kMaxCapsules) {
			return 0;
		}
		Capsule capsule;
		capsule.handle = m_nextHandle++;
		capsule.node.reset(desc.node);
		capsule.localA = toBt(desc.a);
		capsule.localB = toBt(desc.b);
		capsule.radius = desc.radius;
		capsule.sweep = desc.sweep;
		m_capsules.push_back(std::move(capsule));
		return m_capsules.back().handle;
	}

	void CapsuleColliders::set(std::uint32_t handle, const Vec3& a, const Vec3& b, float radius)
	{
		if (!usable(a, b, radius)) {
			return;
		}
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		for (auto& capsule : m_capsules) {
			if (capsule.handle == handle) {
				const btVector3 localA = toBt(a);
				const btVector3 localB = toBt(b);
				capsule.placed = capsule.placed && localA == capsule.localA && localB == capsule.localB;
				capsule.localA = localA;
				capsule.localB = localB;
				capsule.radius = radius;
				return;
			}
		}
	}

	void CapsuleColliders::remove(std::uint32_t handle)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		std::erase_if(m_capsules, [handle](const Capsule& c) { return c.handle == handle; });
	}

	void CapsuleColliders::clear()
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		m_capsules.clear();
	}

	void CapsuleColliders::forgetMotion()
	{
		for (auto& capsule : m_capsules) {
			capsule.placed = false;
		}
	}

	void CapsuleColliders::update(float timeStep)
	{
		const float inverseStep = 1.0f / std::max(timeStep, kMinStepTime);
		for (auto& capsule : m_capsules) {
			const auto& world = capsule.node->world;
			if (!(world.scale > kMinScale) || !std::isfinite(world.scale)) {
				capsule.placed = false;
				continue;
			}
			const btVector3 a = convertNi(world * convertBt(capsule.localA));
			const btVector3 b = convertNi(world * convertBt(capsule.localB));
			capsule.worldRadius = capsule.radius * world.scale;
			if (!usable({ a.x(), a.y(), a.z() }, { b.x(), b.y(), b.z() }, capsule.worldRadius)) {
				capsule.placed = false;
				continue;
			}
			if (capsule.placed && std::max((a - capsule.a).length2(), (b - capsule.b).length2()) > kTeleportDistance * kTeleportDistance) {
				capsule.placed = false;
			}
			if (capsule.placed) {
				capsule.previousA = capsule.a;
				capsule.previousB = capsule.b;
				capsule.velocityA = (a - capsule.a) * inverseStep;
				capsule.velocityB = (b - capsule.b) * inverseStep;
			} else {
				capsule.previousA = a;
				capsule.previousB = b;
				capsule.velocityA.setZero();
				capsule.velocityB.setZero();
				capsule.placed = true;
			}
			capsule.a = a;
			capsule.b = b;

			if (capsule.sweep) {
				const float motion = std::max((a - capsule.previousA).length(), (b - capsule.previousB).length());
				capsule.samples = std::clamp(static_cast<int>(std::ceil(motion / capsule.worldRadius)), 1, kMaxSweepSamples);
				capsule.boundCenter = (a + b + capsule.previousA + capsule.previousB) * 0.25f;
				const float extent2 = std::max({ (a - capsule.boundCenter).length2(), (b - capsule.boundCenter).length2(),
					(capsule.previousA - capsule.boundCenter).length2(), (capsule.previousB - capsule.boundCenter).length2() });
				capsule.boundRadius = std::sqrt(extent2) + capsule.worldRadius;
			} else {
				capsule.samples = 1;
				capsule.boundCenter = (a + b) * 0.5f;
				capsule.boundRadius = (b - a).length() * 0.5f + capsule.worldRadius;
			}
		}
	}

	void CapsuleColliders::project(SkinnedMeshSystem& system, const btVector3& frameOffset) const
	{
		auto& bones = system.getBones();
		if (m_capsules.empty() || bones.empty()) {
			return;
		}
		btVector3 center(0, 0, 0);
		for (auto& bone : bones) {
			center += bone->m_rig.getWorldTransform().getOrigin();
		}
		center = center / static_cast<float>(bones.size()) + frameOffset;
		float systemRadius2 = 0.0f;
		for (auto& bone : bones) {
			systemRadius2 = std::max(systemRadius2, (bone->m_rig.getWorldTransform().getOrigin() + frameOffset - center).length2());
		}
		float systemRadius = std::sqrt(systemRadius2);
		const auto& springs = system.springs();

		for (const auto& capsule : m_capsules) {
			if (!capsule.placed) {
				continue;
			}
			const float reach = capsule.boundRadius + systemRadius;
			if ((center - capsule.boundCenter).length2() > reach * reach) {
				continue;
			}
			const float radius2 = capsule.worldRadius * capsule.worldRadius;
			for (int sample = 1; sample <= capsule.samples; ++sample) {
				const float k = static_cast<float>(sample) / static_cast<float>(capsule.samples);
				const btVector3 a = capsule.previousA.lerp(capsule.a, k);
				const btVector3 b = capsule.previousB.lerp(capsule.b, k);
				const auto push = [&](SkinnedMeshBone& boneA, SkinnedMeshBone* boneB) {
					btRigidBody& bodyA = boneA.m_rig;
					btRigidBody* bodyB = boneB ? &boneB->m_rig : nullptr;
					if (bodyA.isStaticOrKinematicObject() && (!bodyB || bodyB->isStaticOrKinematicObject())) {
						return;
					}
					const btVector3 pa = bodyA.getWorldTransform().getOrigin() + frameOffset;
					const btVector3 pb = bodyB ? bodyB->getWorldTransform().getOrigin() + frameOffset : pa;
					const auto [s, t] = closestOnSegments(a, b, pa, pb);
					btVector3 away = pa.lerp(pb, t) - a.lerp(b, s);
					const float distance2 = away.length2();
					if (distance2 >= radius2) {
						return;
					}
					const auto shares = shareSegmentPush(t, freeInverseMass(bodyA), bodyB ? freeInverseMass(*bodyB) : 0.0f);
					if (!shares) {
						return;
					}
					const float distance = std::sqrt(distance2);
					away = distance2 > kMinVectorLength2 ? away / distance : separatingDirection(b - a, pb - pa);
					const float depth = capsule.worldRadius - distance;
					systemRadius += depth * std::max(shares->a, shares->b);
					const btVector3 springVelocity = bodyB ? bodyA.getLinearVelocity().lerp(bodyB->getLinearVelocity(), t) : bodyA.getLinearVelocity();
					const float inward = std::min((springVelocity - capsule.velocityA.lerp(capsule.velocityB, s)).dot(away), 0.0f);
					if (shares->a > 0.0f) {
						shiftBody(bodyA, away * (depth * shares->a), away * (-inward * shares->a));
					}
					if (shares->b > 0.0f) {
						shiftBody(*bodyB, away * (depth * shares->b), away * (-inward * shares->b));
					}
				};
				for (auto& bone : bones) {
					push(*bone, nullptr);
				}
				for (auto* spring : springs) {
					push(*spring->m_boneA, spring->m_boneB);
				}
			}
		}
	}
}
