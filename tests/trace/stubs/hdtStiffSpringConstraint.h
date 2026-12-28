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

		float oldDiff() const { return m_history; }

		float m_history = 0;  ///< What oldDiff() reports, so a test can tell the recorded history from a default.

		float m_minDistance = 0;
		float m_maxDistance = 0;
		float m_stiffness = 0;
		float m_damping = 0;
		float m_equilibriumPoint = 0;
		bool m_hardLimit = false;
		bool m_correctiveLimit = false;
		SkinnedMeshBone* m_boneA = nullptr;
		SkinnedMeshBone* m_boneB = nullptr;
	};
}
