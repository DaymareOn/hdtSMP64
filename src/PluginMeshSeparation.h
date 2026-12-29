#pragma once

#include "PluginMeshFray.h"
#include "PluginMeshPieces.h"

#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace hdt::meshsep
{
	struct Options
	{
		float noise = 0.0f;
		std::uint32_t seed = 0;
		std::uint32_t smoothing = 0;
		bool splitWeights = false;
		FrayOptions fray;
	};

	constexpr std::uint64_t pairKey(int a, int b)
	{
		return (static_cast<std::uint64_t>(a < b ? a : b) << 32) | static_cast<std::uint32_t>(a < b ? b : a);
	}

	struct ClothBones
	{
		std::unordered_map<RE::BSFixedString, int> byName;
		std::vector<int> group;                       // for each bone, the group of bones it is still joined to
		std::unordered_set<std::uint64_t> tornPairs;  // pairKey of the bones each torn spring joined
	};

	struct AppliedShape
	{
		RE::NiPointer<RE::BSTriShape> shape;
		RE::NiPointer<RE::NiSkinInstance> skinInstance;
		RE::NiPointer<RE::NiSkinPartition> original;
		RE::NiPointer<RE::NiSkinPartition> current;
	};

	// @brief Redraws every skinned shape under root that a tear runs through as separate pieces.
	// @param applied The shapes redrawn so far; a repeat tear starts again from their original mesh.
	// @return False when a torn shape could not be redrawn. It stays as it was.
	bool separateShapes(RE::NiNode* root, const ClothBones& cloth, const Options& options, std::vector<AppliedShape>& applied);

	// @brief Gives every shape its original mesh back and empties the list.
	void restoreShapes(std::vector<AppliedShape>& applied);

	// @brief Frees replaced meshes that no frame in flight can still draw. Call once per frame on the main thread.
	void releaseRetiredMeshes();
}
