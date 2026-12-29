#include "hdtSkinnedMeshSystem.h"

#include "Profiling.h"
#include "hdtBoneScaleConstraint.h"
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

	std::vector<StiffSpringConstraint*> SkinnedMeshSystem::stiffSprings() const
	{
		std::vector<StiffSpringConstraint*> springs;
		const auto add = [&springs](const std::vector<RE::BSTSmartPointer<BoneScaleConstraint>>& constraints) {
			for (auto& c : constraints) {
				if (auto* spring = dynamic_cast<StiffSpringConstraint*>(c.get())) {
					springs.push_back(spring);
				}
			}
		};
		add(m_constraints);
		for (auto& group : m_constraintGroups) {
			add(group->m_constraints);
		}
		return springs;
	}

	void SkinnedMeshSystem::projectHardLimits()
	{
		constexpr int kPasses = 6;
		constexpr float kSlack = 1.015f;

		if (m_hardLimitsDirty) {
			m_hardLimitsDirty = false;
			m_hardSprings = stiffSprings();
			std::erase_if(m_hardSprings, [](const StiffSpringConstraint* spring) { return !spring->m_hardLimit; });
		}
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
