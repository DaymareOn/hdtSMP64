#pragma once

#include "hdtBulletHelper.h"
#include "hdtConstraintGroup.h"
#include <tbb/tbb.h>

namespace hdt
{
	struct SkinnedMeshBone;
	class SkinnedMeshBody;
	class SkinnedMeshShape;
	class SkinnedMeshWorld;
	class BoneScaleConstraint;

	class SkinnedMeshSystem :
		public RE::BSIntrusiveRefCounted
	{
		friend class hdt::SkinnedMeshWorld;

	public:
		virtual ~SkinnedMeshSystem() = default;

		virtual float prepareForRead(float timeStep) { return timeStep; }
		virtual void readTransform(float timeStep);
		virtual void writeTransform();

		void internalUpdate();

		void gather(std::vector<SkinnedMeshBody*>& bodies, std::vector<SkinnedMeshShape*>& shapes);

		bool valid() const { return !m_bones.empty(); }

		std::vector<std::shared_ptr<btCollisionShape>> m_shapeRefs;
		SkinnedMeshWorld* m_world = nullptr;

		bool block_resetting = false;
		std::vector<BoneScaleConstraint*> constraints() const;
		std::vector<class StiffSpringConstraint*> stiffSprings() const;
		std::vector<RE::BSTSmartPointer<SkinnedMeshBone>>& getBones() { return m_bones; };

		// Call after changing which springs have m_hardLimit or which bones have a world contact.
		void markHardLimitsDirty() { m_hardLimitsDirty = true; }
		void projectWorldContacts(const btVector3& frameOffset, float timeStep);
		bool m_capsuleCollisions = false;
		const std::vector<SkinnedMeshBone*>& worldContactBones();
		void resetWorldContacts();
		struct ContactSegment
		{
			SkinnedMeshBone* boneA = nullptr;
			SkinnedMeshBone* boneB = nullptr;
			SkinnedMeshBone::WorldPlane plane;
			float t = 0.5f;
			float sinceCast = 0.0f;
			btVector3 previousA{ 0, 0, 0 };
			btVector3 previousB{ 0, 0, 0 };
			bool seen = false;
		};
		std::vector<ContactSegment>& worldContactSegments();
		void projectHardLimits();
		const std::vector<class StiffSpringConstraint*>& springs();

	protected:
		void rebuildSpringLists();
		bool m_hardLimitsDirty = true;
		std::vector<class StiffSpringConstraint*> m_hardSprings;
		std::vector<class StiffSpringConstraint*> m_springs;
		std::vector<SkinnedMeshBone*> m_contactBones;
		bool m_contactBonesDirty = true;
		std::vector<ContactSegment> m_contactSegments;
		bool m_contactSegmentsDirty = true;
		std::vector<RE::BSTSmartPointer<SkinnedMeshBone>> m_bones;
		std::vector<RE::BSTSmartPointer<SkinnedMeshBody>> m_meshes;
		std::vector<RE::BSTSmartPointer<BoneScaleConstraint>> m_constraints;
		std::vector<RE::BSTSmartPointer<ConstraintGroup>> m_constraintGroups;

	private:
		typedef tbb::task_group task_group;
	};
}
