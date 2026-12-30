#include "hdtSkinnedMeshSystem.h"

#include "Profiling.h"
#include "hdtBoneScaleConstraint.h"
#include "hdtHang.h"
#include "hdtSegmentPush.h"
#include "hdtSkinnedMeshBody.h"
#include "hdtSkinnedMeshShape.h"
#include "hdtStiffSpringConstraint.h"

namespace hdt
{
	void SkinnedMeshSystem::readTransform(float timeStep)
	{
		if (this->block_resetting)
			return;

		HDT_ZONE("hdtSMP64::ReadTransform");

		for (const auto& bone : m_bones) {
			bone->readTransform(timeStep);
		}

		for (auto i : m_constraints) {
			i->scaleConstraint();
		}

		for (auto i : m_constraintGroups) {
			i->scaleConstraint();
		}
	}

	void SkinnedMeshSystem::writeTransform()
	{
		HDT_ZONE("hdtSMP64::WriteTransform");

		for (size_t i = 0; i < m_bones.size(); ++i) {
			if (m_bones[i]->m_rig.isKinematicObject()) {
				continue;
			}

			m_bones[i]->writeTransform();
		}
	}

	std::vector<BoneScaleConstraint*> SkinnedMeshSystem::constraints() const
	{
		std::vector<BoneScaleConstraint*> all;
		const auto add = [&all](const auto& constraints) {
			for (auto& c : constraints) {
				all.push_back(c.get());
			}
		};
		add(m_constraints);
		for (auto& group : m_constraintGroups) {
			add(group->m_constraints);
		}
		return all;
	}

	std::vector<StiffSpringConstraint*> SkinnedMeshSystem::stiffSprings() const
	{
		std::vector<StiffSpringConstraint*> springs;
		for (auto* constraint : constraints()) {
			if (auto* spring = dynamic_cast<StiffSpringConstraint*>(constraint)) {
				springs.push_back(spring);
			}
		}
		return springs;
	}

	const std::vector<SkinnedMeshBone*>& SkinnedMeshSystem::worldContactBones()
	{
		rebuildSpringLists();
		if (m_contactBonesDirty) {
			m_contactBonesDirty = false;
			m_contactBones.clear();
			for (auto& bone : m_bones) {
				if (bone->m_worldContact != SkinnedMeshBone::WorldContact::None) {
					m_contactBones.push_back(bone.get());
				}
			}
		}
		return m_contactBones;
	}

	std::vector<SkinnedMeshSystem::ContactSegment>& SkinnedMeshSystem::worldContactSegments()
	{
		rebuildSpringLists();
		if (m_contactSegmentsDirty) {
			m_contactSegmentsDirty = false;
			// Both lists follow the order of the springs, so a segment that stays keeps its plane by one walk along the old list.
			const auto previous = std::exchange(m_contactSegments, {});
			auto from = previous.begin();
			for (auto* spring : m_springs) {
				auto* a = spring->m_boneA;
				auto* b = spring->m_boneB;
				if (a && b && a != b && a->m_worldContact == SkinnedMeshBone::WorldContact::Surface &&
					b->m_worldContact == SkinnedMeshBone::WorldContact::Surface) {
					const auto same = std::find_if(from, previous.end(), [&](const auto& old) { return old.boneA == a && old.boneB == b; });
					if (same != previous.end()) {
						m_contactSegments.push_back(*same);
						from = same + 1;
					} else {
						m_contactSegments.push_back({ .boneA = a, .boneB = b });
					}
				}
			}
		}
		return m_contactSegments;
	}

	void SkinnedMeshSystem::projectWorldContacts(const btVector3& frameOffset, float timeStep)
	{
		constexpr float kMaxEndPush = 64.0f;
		constexpr int kPlanePasses = 4;
		constexpr float kSettled = 0.01f;
		// Returns whether the bone moved, so that the planes before this one need another look.
		const auto project = [&](SkinnedMeshBone& bone, const SkinnedMeshBone::WorldPlane& plane, bool maySlide = true, bool end = false) {
			btRigidBody& body = bone.m_rig;
			if (!plane.valid || body.isStaticOrKinematicObject()) {
				return false;
			}
			float margin = bone.m_worldContactMargin;
			const btVector3 position = body.getWorldTransform().getOrigin() + frameOffset;
			btVector3 slide(0, 0, 0);
			if (bone.m_contact->restKnown) {
				const float restClearance = plane.normal.dot(bone.m_contact->rest - plane.point);
				if (end && restClearance < 0.0f) {
					return false;
				}
				if (maySlide) {
					slide = slideToHang(position, bone.m_contact->rest, plane.normal, margin, restClearance, timeStep);
				}
				margin = std::min(margin, restClearance);
			}
			const float penetration = margin - plane.normal.dot(position - plane.point);
			if (penetration < 0.0f || (end && penetration > kMaxEndPush)) {
				return false;
			}
			const float inward = std::min(body.getLinearVelocity().dot(plane.normal), 0.0f);
			shiftBody(body, plane.normal * penetration + slide, plane.normal * -inward + stopAgainstSlide(body.getLinearVelocity(), slide));
			return penetration > kSettled || slide.length2() > kSettled * kSettled;
		};

		for (auto* bone : worldContactBones()) {
			if (!bone->m_worldContactEnabled) {
				continue;
			}
			btRigidBody& body = bone->m_rig;
			if (body.isStaticOrKinematicObject()) {
				continue;
			}
			for (int pass = 0; pass < kPlanePasses; ++pass) {
				bool moved = project(*bone, bone->m_contact->plane, pass == 0);
				for (const auto& plane : bone->m_contact->extraPlanes) {
					moved |= project(*bone, plane, pass == 0);
				}
				if (!moved) {
					break;
				}
			}
		}

		for (auto& segment : m_contactSegments) {
			const auto& plane = segment.plane;
			if (!plane.valid || !segment.boneA->m_worldContactEnabled || !segment.boneB->m_worldContactEnabled) {
				continue;
			}
			project(*segment.boneA, plane, true, true);
			project(*segment.boneB, plane, true, true);
			btRigidBody& bodyA = segment.boneA->m_rig;
			btRigidBody& bodyB = segment.boneB->m_rig;
			const float weightA = 1.0f - segment.t;
			const float weightB = segment.t;
			const auto shares = shareSegmentPush(segment.t, freeInverseMass(bodyA), freeInverseMass(bodyB));
			if (!shares) {
				continue;
			}
			const btVector3 point = bodyA.getWorldTransform().getOrigin() * weightA + bodyB.getWorldTransform().getOrigin() * weightB + frameOffset;
			float margin = std::min(segment.boneA->m_worldContactMargin, segment.boneB->m_worldContactMargin);
			if (segment.boneA->m_contact->restKnown && segment.boneB->m_contact->restKnown) {
				const btVector3 restPoint = segment.boneA->m_contact->rest * weightA + segment.boneB->m_contact->rest * weightB;
				margin = std::min(margin, plane.normal.dot(restPoint - plane.point));
			}
			const float penetration = margin - plane.normal.dot(point - plane.point);
			if (penetration < 0.0f) {
				continue;
			}
			const float inward = std::min(plane.normal.dot(bodyA.getLinearVelocity() * weightA + bodyB.getLinearVelocity() * weightB), 0.0f);
			if (shares->a > 0.0f) {
				shiftBody(bodyA, plane.normal * (penetration * shares->a), plane.normal * (-inward * shares->a));
			}
			if (shares->b > 0.0f) {
				shiftBody(bodyB, plane.normal * (penetration * shares->b), plane.normal * (-inward * shares->b));
			}
		}

		for (auto* bone : m_contactBones) {
			for (int pass = 0; bone->m_worldContactEnabled && pass < kPlanePasses; ++pass) {
				bool moved = false;
				for (const auto& plane : bone->m_contact->backstops) {
					moved |= project(*bone, plane, pass == 0);
				}
				if (!moved) {
					break;
				}
			}
		}
	}

	void SkinnedMeshSystem::rebuildSpringLists()
	{
		if (!m_hardLimitsDirty) {
			return;
		}
		m_hardLimitsDirty = false;
		m_contactBonesDirty = true;
		m_contactSegmentsDirty = true;
		m_springs = stiffSprings();
		std::erase_if(m_springs, [](const StiffSpringConstraint* spring) { return spring->m_broken; });
		m_hardSprings.clear();
		std::copy_if(m_springs.begin(), m_springs.end(), std::back_inserter(m_hardSprings),
			[](const StiffSpringConstraint* spring) { return spring->m_hardLimit; });
		for (auto& bone : m_bones) {
			if (bone->m_contact) {
				bone->m_contact->forgetRest();
			}
		}
	}

	void SkinnedMeshSystem::resetWorldContacts()
	{
		for (auto& bone : m_bones) {
			if (bone->m_contact) {
				bone->m_contact->reset();
			}
		}
		for (auto& segment : m_contactSegments) {
			segment.plane.valid = false;
			segment.seen = false;
		}
	}

	const std::vector<StiffSpringConstraint*>& SkinnedMeshSystem::springs()
	{
		rebuildSpringLists();
		return m_springs;
	}

	void SkinnedMeshSystem::projectHardLimits()
	{
		constexpr int kPasses = 6;
		constexpr float kSlack = 1.015f;

		rebuildSpringLists();
		for (int pass = 0; pass < kPasses; ++pass) {
			bool moved = false;
			for (size_t i = 0; i < m_hardSprings.size(); ++i) {
				auto* spring = m_hardSprings[pass % 2 ? m_hardSprings.size() - 1 - i : i];
				if (spring->isEnabled()) {
					moved |= spring->projectMaxLength(spring->m_maxDistance * kSlack);
				}
			}
			if (!moved) {
				break;
			}
		}
	}

	void SkinnedMeshSystem::internalUpdate()
	{
		HDT_ZONE("hdtSMP64::SystemInternalUpdate");

		for (auto& i : m_bones)
			i->internalUpdate();

		for (auto& i : m_meshes)
			i->updateBoundingSphereAabb();
	}

	void SkinnedMeshSystem::gather(std::vector<SkinnedMeshBody*>& bodies, std::vector<SkinnedMeshShape*>& shapes)
	{
		for (auto& i : m_meshes) {
			bodies.push_back(i.get());
			shapes.push_back(i->m_shape.get());
			auto triShape = dynamic_cast<PerTriangleShape*>(i->m_shape.get());

			if (triShape) {
				shapes.push_back(triShape->m_verticesCollision.get());
			}
		}
	}
}
