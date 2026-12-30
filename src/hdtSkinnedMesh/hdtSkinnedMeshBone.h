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
		static constexpr int kExtraWorldPlanes = 2;
		static constexpr int kWorldBackstops = 4;
		struct WorldContactState
		{
			BT_DECLARE_ALIGNED_ALLOCATOR();

			WorldPlane plane;
			WorldPlane extraPlanes[kExtraWorldPlanes];
			btVector3 previous{ 0, 0, 0 };
			bool seen = false;
			btVector3 rest{ 0, 0, 0 };
			bool restKnown = false;
			// The fixed walls around the place where the bone hangs, kept while its pin stays put so that no missed ray lets it through.
			WorldPlane backstops[kWorldBackstops];
			// How far a wall's collision lies in front of a bone that hangs behind it, as in a recess; 0 for a bone that does not.
			float recessDepth = 0.0f;
			float backstopWait = 0.0f;
			int backstopTries = 0;
			btVector3 backstopAnchor{ 0, 0, 0 };
			const SkinnedMeshBone* pin = nullptr;
			btVector3 pinOrigin{ 0, 0, 0 };
			bool hangLearned = false;
			float hangScale = 1.0f;
			// Set once a pin has held the bone: when it is torn off it has no place to hang any more.
			bool hung = false;

			void clearPlanes()
			{
				plane.valid = false;
				for (auto& extra : extraPlanes) {
					extra.valid = false;
				}
			}
			void forgetBackstops()
			{
				for (auto& backstop : backstops) {
					backstop.valid = false;
				}
				recessDepth = 0.0f;
				backstopWait = 0.0f;
				backstopTries = 0;
			}
			void forgetRest()
			{
				restKnown = false;
				hangLearned = false;
				pin = nullptr;
				clearPlanes();
				forgetBackstops();
			}
			void reset()
			{
				forgetRest();
				seen = false;
			}
		};
		void setWorldContact(WorldContact mode)
		{
			m_worldContact = mode;
			m_contact = mode == WorldContact::None ? nullptr : std::make_unique<WorldContactState>();
		}
		float m_windFactor = 1.0f;  // Mapped to <wind-factor> in the XML. Acts as a multiplier for the global wind force applied to this bone (0.0 = no wind, 2.0 = double wind)

		btRigidBody m_rig;
		btVector3 m_windForce{ 0, 0, 0 };
		float m_windTwist = 1.0f;
		WorldContact m_worldContact = WorldContact::None;
		bool m_worldContactEnabled = true;
		float m_worldContactMargin = 0.75f;
		/// Set only while m_worldContact is not None.
		std::unique_ptr<WorldContactState> m_contact;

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
