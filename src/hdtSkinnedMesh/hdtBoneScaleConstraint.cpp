#include "hdtBoneScaleConstraint.h"

namespace hdt
{
	BoneScaleConstraint::BoneScaleConstraint(SkinnedMeshBone* a, SkinnedMeshBone* b, btTypedConstraint* constraint) :
		m_scaleA(1), m_scaleB(1), m_boneA(a), m_boneB(b), m_constraint(constraint)
	{
	}

	BoneScaleConstraint::~BoneScaleConstraint()
	{
	}

	float BoneScaleConstraint::weightedScale(float factorA, float factorB) const
	{
		const float weightA = m_boneA->m_rig.getInvMass();
		const float weightB = m_boneB->m_rig.getInvMass();
		const float sum = weightA + weightB;
		return sum > 0.0f ? (factorA * weightA + factorB * weightB) / sum : (factorA + factorB) * 0.5f;
	}
}
