#include <doctest/doctest.h>

#include "PluginMeshPieces.h"

#include <array>

using namespace hdt::meshsep;

namespace
{
	// Bones 0 and 1 are in piece 0, bones 2 and 3 in piece 1, bone 4 is not cloth.
	constexpr std::array<int, 5> kComponents{ 0, 0, 1, 1, -1 };

	struct Vertex
	{
		std::array<std::uint8_t, 4> bones;
		std::array<float, 4> weights;
		std::uint8_t dominant;
		std::uint16_t piece;

		void settle() { settlePiece(bones, weights, kComponents, dominant, piece); }
	};
}

TEST_CASE("a vertex smoothed into the neighbouring piece takes its heaviest bone there")
{
	Vertex v{ { 0, 2, 3, 1 }, { 0.5f, 0.1f, 0.3f, 0.1f }, 0, 1 };
	v.settle();
	CHECK(v.piece == 1);
	CHECK(v.dominant == 3);
}

TEST_CASE("a vertex with no weight in its new piece goes back")
{
	Vertex v{ { 0, 1, 2, 4 }, { 0.6f, 0.2f, 0.0f, 0.2f }, 0, 1 };
	v.settle();
	CHECK(v.piece == 0);
	CHECK(v.dominant == 0);
}

TEST_CASE("a vertex already in its dominant bone's piece is unchanged")
{
	Vertex v{ { 0, 1, 2, 3 }, { 0.4f, 0.3f, 0.2f, 0.1f }, 0, 0 };
	v.settle();
	CHECK(v.piece == 0);
	CHECK(v.dominant == 0);
}

TEST_CASE("a vertex without cloth bones is left alone")
{
	Vertex v{ { 4, 4, 4, 4 }, { 1.0f, 0.0f, 0.0f, 0.0f }, kNoBone, kNoPiece };
	v.settle();
	CHECK(v.piece == kNoPiece);
	CHECK(v.dominant == kNoBone);
}

TEST_CASE("bones are grouped by the constraints that still join them")
{
	const std::vector<std::pair<int, int>> links{ { 0, 1 }, { 3, 2 }, { 1, 4 }, { 4, 0 } };
	const auto group = connectedGroups(6, links);
	CHECK(group[0] == group[1]);
	CHECK(group[0] == group[4]);
	CHECK(group[2] == group[3]);
	CHECK(group[0] != group[2]);
	CHECK(group[5] != group[0]);
	CHECK(group[5] != group[2]);
}

TEST_CASE("smoothing moves a lone vertex to its neighbours' piece and leaves a straight cut alone")
{
	// Two rows of quads, four vertices to a row.
	std::vector<std::uint16_t> indices;
	for (std::uint16_t row = 0; row < 2; ++row) {
		for (std::uint16_t column = 0; column < 3; ++column) {
			const auto a = static_cast<std::uint16_t>(row * 4 + column);
			for (const int step : { 0, 1, 4, 1, 5, 4 }) {
				indices.push_back(static_cast<std::uint16_t>(a + step));
			}
		}
	}
	std::vector<std::uint16_t> piece{ 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, kNoPiece };
	smoothPieces(piece, indices, 1);
	CHECK(piece == std::vector<std::uint16_t>{ 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, kNoPiece });

	const std::vector<std::uint16_t> straight{ 0, 0, 7, 7, 0, 0, 7, 7, 0, 0, 7, 7 };
	piece = straight;
	smoothPieces(piece, indices, 4);
	CHECK(piece == straight);
}

TEST_CASE("smoothing leaves a vertex alone when two other pieces tie")
{
	const std::vector<std::uint16_t> before{ 0, 1, 2, 1, 2 };
	const std::vector<std::vector<std::uint16_t>> fans{ { 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1 }, { 0, 2, 3, 0, 3, 4, 0, 4, 1, 0, 1, 2 } };
	for (const auto& fan : fans) {
		auto piece = before;
		smoothPieces(piece, fan, 1);
		CHECK(piece[0] == 0);
	}
}

TEST_CASE("smoothing ignores indices outside the mesh")
{
	std::vector<std::uint16_t> piece{ 0, 0, 1 };
	piece.reserve(16);
	std::fill_n(piece.data() + piece.size(), 13, std::uint16_t{ 5 });  // what a read past the end would find
	const std::vector<std::uint16_t> indices{ 0, 9, 9, 0, 9, 9, 0, 1, 2 };
	smoothPieces(piece, indices, 1);
	CHECK(piece == std::vector<std::uint16_t>{ 0, 0, 0 });
}

TEST_CASE("a vertex is found in the partition's own arrays")
{
	using Slots = std::vector<std::uint16_t>;
	CHECK(partitionSlots({}, 4, Slots{ 3, 0, 3 }) == Slots{ 3, 0, 3 });
	CHECK(partitionSlots(Slots{ 0, 2, 5 }, 3, Slots{ 5, 2, 0 }) == Slots{ 2, 1, 0 });
}

TEST_CASE("a vertex the partition does not list has no place in it")
{
	using Slots = std::vector<std::uint16_t>;
	CHECK(partitionSlots({}, 4, Slots{ 4 }).empty());
	CHECK(partitionSlots(Slots{ 0, 2, 5 }, 3, Slots{ 0, 1 }).empty());
	CHECK(partitionSlots(Slots{ 0, 2, 5 }, 3, Slots{ 6 }).empty());
}
