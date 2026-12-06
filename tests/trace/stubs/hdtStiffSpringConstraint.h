#pragma once

#include "hdtBulletHelper.h"

namespace hdt
{
	struct SkinnedMeshBone;

	class StiffSpringConstraint : public btPoint2PointConstraint
	{
	public:
		BT_DECLARE_ALIGNED_ALLOCATOR();
		using btPoint2PointConstraint::btPoint2PointConstraint;

		float oldDiff() const { return 0; }

		float m_minDistance = 0;
		float m_maxDistance = 0;
		float m_stiffness = 0;
		float m_damping = 0;
		float m_equilibriumPoint = 0;
		SkinnedMeshBone* m_boneA = nullptr;
		SkinnedMeshBone* m_boneB = nullptr;
	};
}
