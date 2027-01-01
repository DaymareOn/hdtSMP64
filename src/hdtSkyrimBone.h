#pragma once

#include "hdtConvertNi.h"
#include "hdtSkinnedMesh/hdtSkinnedMeshBone.h"

#include <optional>

namespace hdt
{
	class SkyrimBone : public SkinnedMeshBone
	{
	public:
		SkyrimBone(const RE::BSFixedString& name, RE::NiNode* node, RE::NiNode* skeleton, btRigidBody::btRigidBodyConstructionInfo& ci);

		void readTransform(float timeStep) override;
		void writeTransform() override;

		/// Continues from the transforms of the bone that this one replaces.
		void inheritTransforms(const SkyrimBone& replaced);

		int m_depth;
		RE::NiPointer<RE::NiNode> m_node;
		RE::NiPointer<RE::NiNode> m_skeleton;
		RE::NiPointer<RE::NiAVObject> m_pinTarget;
		std::optional<btTransform> m_floor;

	private:
		btQsTransform readNode();

		int m_forceUpdateType;
		btQsTransform m_lastValidNode;
		bool m_invalidNodeLogged = false;
	};
}
