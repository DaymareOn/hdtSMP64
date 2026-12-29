#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <iterator>
#include <numeric>
#include <span>
#include <utility>
#include <vector>

namespace hdt::meshsep
{
	constexpr std::uint16_t kNoPiece = 0xFFFF;
	constexpr std::uint8_t kNoBone = 0xFF;
	constexpr std::uint16_t kNoSlot = 0xFFFF;
	constexpr std::size_t kBonesPerVertex = 4;

	struct SkinWeights
	{
		std::array<float, kBonesPerVertex> weights{};
		std::array<std::uint8_t, kBonesPerVertex> bones{};
	};

	// @brief Finds each vertex's place in a skin partition's own arrays, which list only the vertices its triangles use.
	// @param vertexMap The stored vertex behind each place; empty when the two are numbered alike.
	// @return One place per vertex, or nothing when the partition lacks one of them.
	inline std::vector<std::uint16_t> partitionSlots(std::span<const std::uint16_t> vertexMap, std::size_t partitionVertices, std::span<const std::uint16_t> vertices)
	{
		std::vector<std::uint16_t> slotOf(vertexMap.empty() ? partitionVertices : 0);
		std::iota(slotOf.begin(), slotOf.end(), std::uint16_t{ 0 });
		for (std::size_t slot = 0; slot < vertexMap.size(); ++slot) {
			if (vertexMap[slot] >= slotOf.size()) {
				slotOf.resize(vertexMap[slot] + std::size_t{ 1 }, kNoSlot);
			}
			slotOf[vertexMap[slot]] = static_cast<std::uint16_t>(slot);
		}
		std::vector<std::uint16_t> slots;
		slots.reserve(vertices.size());
		for (const auto vertex : vertices) {
			if (vertex >= slotOf.size() || slotOf[vertex] == kNoSlot) {
				return {};
			}
			slots.push_back(slotOf[vertex]);
		}
		return slots;
	}

	// @brief A repeatable random number from 0 to 1 for three whole numbers.
	constexpr float hash01(std::uint32_t a, std::uint32_t b, std::uint32_t seed)
	{
		std::uint32_t h = a * 0x9E3779B1u ^ (b + 1u) * 0x85EBCA6Bu ^ seed * 0xC2B2AE35u;
		h ^= h >> 15;
		h *= 0x2C1B3C6Du;
		h ^= h >> 12;
		h *= 0x297A2D39u;
		h ^= h >> 15;
		return static_cast<float>(h & 0xFFFFFFu) / static_cast<float>(0xFFFFFFu);
	}

	// @brief Makes a vertex's dominant bone belong to its piece, so splitting its weights always leaves some.
	// @param boneComponent Component of each local bone, negative for a bone outside the cloth.
	// @param dominant Heaviest cloth bone on input; the heaviest one inside the piece on output.
	// @param piece Goes back to the dominant bone's component when the vertex has no weight in it.
	inline void settlePiece(std::span<const std::uint8_t> bones, std::span<const float> weights, std::span<const int> boneComponent, std::uint8_t& dominant, std::uint16_t& piece)
	{
		if (piece == kNoPiece || dominant >= boneComponent.size()) {
			return;
		}
		float heaviest = 0.0f;
		std::uint8_t inPiece = kNoBone;
		for (std::size_t k = 0; k < bones.size(); ++k) {
			if (bones[k] < boneComponent.size() && boneComponent[bones[k]] == piece && weights[k] > heaviest) {
				heaviest = weights[k];
				inPiece = bones[k];
			}
		}
		if (inPiece != kNoBone) {
			dominant = inPiece;
		} else {
			piece = static_cast<std::uint16_t>(boneComponent[dominant]);
		}
	}

	// @brief Numbers each item with the group it is in: items joined by links, directly or through others, share a number.
	inline std::vector<int> connectedGroups(std::size_t count, std::span<const std::pair<int, int>> links)
	{
		std::vector<int> parent(count);
		std::iota(parent.begin(), parent.end(), 0);
		const auto find = [&parent](int i) {
			while (parent[i] != i) {
				parent[i] = parent[parent[i]];
				i = parent[i];
			}
			return i;
		};
		for (const auto& [a, b] : links) {
			parent[find(a)] = find(b);
		}
		for (std::size_t i = 0; i < count; ++i) {
			parent[i] = find(static_cast<int>(i));
		}
		return parent;
	}

	// @brief Moves each vertex, once per pass, to the piece most of its neighbours are in. A tie leaves it where it is.
	inline void smoothPieces(std::vector<std::uint16_t>& piece, std::span<const std::uint16_t> indices, std::uint32_t passes)
	{
		const std::size_t triangles = indices.size() / 3;
		const std::size_t vertexCount = piece.size();
		std::vector<std::uint32_t> start(vertexCount + 1, 0);
		for (std::size_t i = 0; i < triangles * 3; ++i) {
			if (indices[i] < vertexCount) {
				start[indices[i] + 1] += 2;
			}
		}
		for (std::size_t v = 0; v < vertexCount; ++v) {
			start[v + 1] += start[v];
		}
		std::vector<std::uint32_t> fill(start.begin(), start.end() - 1);
		std::vector<std::uint16_t> neighbours(start[vertexCount]);
		for (std::size_t t = 0; t < triangles; ++t) {
			for (int corner = 0; corner < 3; ++corner) {
				const std::uint16_t v = indices[t * 3 + corner];
				if (v >= vertexCount) {
					continue;
				}
				for (const int step : { 1, 2 }) {
					if (const auto neighbour = indices[t * 3 + (corner + step) % 3]; neighbour < vertexCount) {
						neighbours[fill[v]++] = neighbour;
					}
				}
			}
		}
		std::vector<std::uint16_t> next(piece);
		std::vector<std::pair<std::uint16_t, std::uint32_t>> votes;
		for (std::uint32_t pass = 0; pass < passes; ++pass) {
			for (std::size_t v = 0; v < vertexCount; ++v) {
				if (piece[v] == kNoPiece) {
					continue;
				}
				votes.assign(1, { piece[v], 1u });
				for (std::uint32_t i = start[v]; i < fill[v]; ++i) {
					const std::uint16_t neighbour = piece[neighbours[i]];
					if (neighbour == kNoPiece) {
						continue;
					}
					auto found = std::find_if(votes.begin(), votes.end(), [neighbour](const auto& vote) { return vote.first == neighbour; });
					if (found == votes.end()) {
						votes.push_back({ neighbour, 1u });
					} else {
						++found->second;
					}
				}
				auto best = votes.begin();
				bool tied = false;
				for (auto it = std::next(best); it != votes.end(); ++it) {
					if (it->second > best->second) {
						best = it;
						tied = false;
					} else if (it->second == best->second) {
						tied = true;
					}
				}
				next[v] = tied ? piece[v] : best->first;
			}
			piece = next;
		}
	}
}
