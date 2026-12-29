#pragma once

#include "hdtAABB.h"
#include "hdtBulletHelper.h"
#include <memory>

namespace hdt
{
	class SkinnedMeshBody;
	_CRT_ALIGN(16)
	struct SkinnedMeshBone :
		public RE::BSIntrusiveRefCounted
	{
		BT_DECLARE_ALIGNED_ALLOCATOR();

		SkinnedMeshBone(const RE::BSFixedString& name, btRigidBody::btRigidBodyConstructionInfo& ci);
		virtual ~SkinnedMeshBone();

		RE::BSFixedString m_name;
		float m_marginMultipler;
		float m_boudingSphereMultipler = 1.0f;
		float m_gravityFactor = 1.0f;
		btVector3 m_windForce{ 0, 0, 0 };
		enum class WorldContact : std::uint8_t
		{
			None,
			Surface,
			Floor,
		};
		struct WorldPlane
		{
			btVector3 point{ 0, 0, 0 };
			btVector3 normal{ 0, 0, 1 };
			float age = 0.0f;
			bool valid = false;
			bool fixed = false;
		};
		WorldContact m_worldContact = WorldContact::None;
		bool m_worldContactEnabled = true;
		float m_worldContactMargin = 0.75f;
		WorldPlane m_worldPlane;
		static constexpr int kExtraWorldPlanes = 2;
		WorldPlane m_worldExtraPlanes[kExtraWorldPlanes];
		void clearWorldPlanes()
		{
			m_worldPlane.valid = false;
			for (auto& plane : m_worldExtraPlanes) {
				plane.valid = false;
			}
		}
		btVector3 m_worldContactPrevious{ 0, 0, 0 };
		bool m_worldContactSeen = false;
		btVector3 m_worldContactRest{ 0, 0, 0 };
		bool m_worldContactRestKnown = false;
		// The fixed walls around the place where the bone hangs, kept while its pin stays put so that no missed ray lets it through.
		static constexpr int kWorldBackstops = 4;
		WorldPlane m_worldBackstops[kWorldBackstops];
		// How far a wall's collision lies in front of a bone that hangs behind it, as in a recess; 0 for a bone that does not.
		float m_worldRecessDepth = 0.0f;
		float m_worldBackstopWait = 0.0f;
		int m_worldBackstopTries = 0;
		btVector3 m_worldBackstopAnchor{ 0, 0, 0 };
		const SkinnedMeshBone* m_worldContactPin = nullptr;
		btVector3 m_worldContactPinOrigin{ 0, 0, 0 };
		bool m_worldHangLearned = false;
		float m_worldHangScale = 1.0f;
		// Set once a pin has held the bone: when it is torn off it has no place to hang any more.
		bool m_worldHung = false;
		void forgetBackstops()
		{
			for (auto& plane : m_worldBackstops) {
				plane.valid = false;
			}
			m_worldRecessDepth = 0.0f;
			m_worldBackstopWait = 0.0f;
			m_worldBackstopTries = 0;
		}
		void forgetWorldRest()
		{
			m_worldContactRestKnown = false;
			m_worldHangLearned = false;
			m_worldContactPin = nullptr;
			clearWorldPlanes();
			forgetBackstops();
		}
		void resetWorldContact()
		{
			forgetWorldRest();
			m_worldContactSeen = false;
		}
		float m_windTwist = 1.0f;
		float m_windFactor = 1.0f;  // Mapped to <wind-factor> in the XML. Acts as a multiplier for the global wind force applied to this bone (0.0 = no wind, 2.0 = double wind)

		btRigidBody m_rig;
		btTransform m_localToRig;
		btTransform m_rigToLocal;
		btQsTransform m_currentTransform;

		std::vector<RE::BSFixedString> m_canCollideWithBone;
		std::vector<RE::BSFixedString> m_noCollideWithBone;

		virtual void readTransform(float timeStep) = 0;
		virtual void writeTransform() = 0;

		void internalUpdate();

		bool canCollideWith(SkinnedMeshBone* rhs);
	};
}
