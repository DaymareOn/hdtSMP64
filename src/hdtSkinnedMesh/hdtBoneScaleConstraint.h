#pragma once

#include "hdtBulletHelper.h"
#include "hdtSkinnedMeshBody.h"

namespace hdt
{
	class alignas(16) BoneScaleConstraint : public RefObject
	{
	public:
		BoneScaleConstraint(SkinnedMeshBone* a, SkinnedMeshBone* b, btTypedConstraint* constraint);
		virtual ~BoneScaleConstraint();

		virtual void scaleConstraint() = 0;

		btTypedConstraint* getConstraint() const { return m_constraint; }

		// @brief The mean of both bones' scale changes, weighted by inverse mass; even when neither bone can move.
		float weightedScale(float factorA, float factorB) const;

		float m_scaleA, m_scaleB;

		SkinnedMeshBone* m_boneA;
		SkinnedMeshBone* m_boneB;
		btTypedConstraint* m_constraint;
	};
}
