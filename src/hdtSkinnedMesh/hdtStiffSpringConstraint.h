#pragma once

#include "hdtBoneScaleConstraint.h"
#include "hdtBulletHelper.h"

namespace hdt
{
	class StiffSpringConstraint :
		public BoneScaleConstraint,
		public btTypedConstraint
	{
	public:
		BT_DECLARE_ALIGNED_ALLOCATOR();

		StiffSpringConstraint(SkinnedMeshBone* a, SkinnedMeshBone* b);
		virtual ~StiffSpringConstraint() override = default;

		void scaleConstraint() override;

		// 0 or less uses the world default.
		void overrideSolverIterations(int iterations);

		// False when the bones were already within maxLength.
		bool projectMaxLength(float maxLength);

		float m_minDistance;
		float m_maxDistance;
		float m_stiffness;
		float m_damping;
		float m_equilibriumPoint;
		bool m_hardLimit = false;
		bool m_broken = false;
		bool m_correctiveLimit = false;

		/// The previous step's distance from equilibrium, which the next step's spring and damping forces use.
		float oldDiff() const { return m_oldDiff; }

	protected:
		float m_oldDiff;

		///internal method used by the constraint solver, don't use them directly
		void getInfo1(btConstraintInfo1* info) override;
		///internal method used by the constraint solver, don't use them directly
		void getInfo2(btConstraintInfo2* info) override;

		///override the default global value of a parameter (such as ERP or CFM), optionally provide the axis (0..5).
		///If no axis is provided, it uses the default axis for this constraint.
		void setParam([[maybe_unused]] int num, [[maybe_unused]] btScalar value, [[maybe_unused]] int axis = -1) override {
		};

		///return the local value of parameter
		btScalar getParam([[maybe_unused]] int num, [[maybe_unused]] int axis = -1) const override { return 0; };
	};
}
