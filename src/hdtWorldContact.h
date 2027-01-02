#pragma once

#include "hdtSkinnedMesh/hdtSkinnedMeshSystem.h"

#include <optional>

namespace hdt
{
	// Finds the world surfaces that bones with <world-contact> must stay in front of. Main thread only, while the
	// simulation is not stepping; the step then keeps each bone in front of the plane found here.
	class WorldContactSampler
	{
	public:
		static void update(float timeStep, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems);
		/// Height of the first solid surface within @p reach below @p from.
		static std::optional<float> floorBelow(const btVector3& from, float reach);
		static void reset(const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems);
	};
}
