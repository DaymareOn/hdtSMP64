#pragma once

#include "PluginAPI.h"
#include "hdtSkinnedMesh/hdtSkinnedMeshSystem.h"

#include <vector>

namespace hdt
{
	class CapsuleColliders
	{
	public:
		static CapsuleColliders& instance();

		// Add, set and remove take the simulation lock; call them from the main thread, outside a step.
		std::uint32_t add(const CapsuleColliderDesc& desc);
		void set(std::uint32_t handle, const Vec3& a, const Vec3& b, float radius);
		void remove(std::uint32_t handle);
		void clear();

		// Reads every node's transform. Main thread, with the simulation lock held and no step running.
		void update(float timeStep);
		// The next update starts from where the nodes are then, with no sweep or speed. Same context as update.
		void forgetMotion();
		void project(SkinnedMeshSystem& system, const btVector3& frameOffset) const;

	private:
		struct Capsule
		{
			std::uint32_t handle{ 0 };
			RE::NiPointer<RE::NiAVObject> node;
			btVector3 localA, localB;
			float radius{ 0.0f };
			bool sweep{ false };
			btVector3 a, b, previousA, previousB;
			btVector3 velocityA{ 0, 0, 0 }, velocityB{ 0, 0, 0 };
			float worldRadius{ 0.0f };
			bool placed{ false };
			int samples{ 1 };
			btVector3 boundCenter{ 0, 0, 0 };
			float boundRadius{ 0.0f };
		};

		std::vector<Capsule> m_capsules;
		std::uint32_t m_nextHandle{ 1 };
	};
}
