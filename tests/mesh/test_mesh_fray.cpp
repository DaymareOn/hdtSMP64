#include <doctest/doctest.h>

#include "PluginMeshFray.h"

using namespace hdt::meshsep;

namespace
{
	constexpr FrayOptions kMedium{ 2.6f, 1.05f, 0.28f, 1.25f, 0.09f, 7.0f, 100000, 7 };

	// A sheet of 10-unit squares in the XY plane facing +Z, cut across the middle row. withBack adds a second face behind it.
	struct Sheet
	{
		static constexpr int kColumns = 6;
		static constexpr int kRows = 5;

		std::vector<btVector3> positions;
		std::vector<Uv> uvs;
		std::vector<std::uint16_t> piece;
		std::vector<std::uint16_t> uncut;
		std::vector<std::uint16_t> torn;

		explicit Sheet(bool withBack = false)
		{
			addFace(false);
			if (withBack) {
				addFace(true);
			}
		}

		void addFace(bool back)
		{
			const int first = static_cast<int>(positions.size());
			for (int row = 0; row <= kRows; ++row) {
				for (int column = 0; column <= kColumns; ++column) {
					positions.emplace_back(column * 10.0f, row * 10.0f, 0.0f);
					uvs.push_back({ column / 6.0f, row / 5.0f });
					piece.push_back(row <= kRows / 2 ? 0 : 1);
				}
			}
			for (int row = 0; row < kRows; ++row) {
				for (int column = 0; column < kColumns; ++column) {
					const int a = first + row * (kColumns + 1) + column;
					const int c = a + kColumns + 1;
					for (auto triangle : { std::array{ a, a + 1, c }, std::array{ a + 1, c + 1, c } }) {
						if (back) {
							std::swap(triangle[1], triangle[2]);
						}
						for (const int v : triangle) {
							uncut.push_back(static_cast<std::uint16_t>(v));
							torn.push_back(row == kRows / 2 ? 0 : static_cast<std::uint16_t>(v));
						}
					}
				}
			}
		}

		// Leaves the cut open only from the left edge up to this column.
		void closeFrom(int column)
		{
			std::fill(piece.begin(), piece.end(), std::uint16_t{ 0 });
			for (std::size_t t = 0; t < uncut.size(); t += 3) {
				const float left = std::min({ positions[uncut[t]].x(), positions[uncut[t + 1]].x(), positions[uncut[t + 2]].x() });
				if (left >= column * 10.0f) {
					std::copy_n(uncut.begin() + t, 3, torn.begin() + t);
				}
			}
		}

		TornMesh mesh() const { return { positions, uvs, piece, uncut, torn }; }
		std::vector<TornEdge> tornEdges() const { return findTornEdges(mesh(), weldVertices(mesh())); }
	};

	btVector3 at(const Sheet& sheet, const Fray& fray, std::uint16_t index)
	{
		return index < sheet.positions.size() ? sheet.positions[index] : fray.vertices.at(index - sheet.positions.size()).position;
	}
}

TEST_CASE("only the edges made by the tear are frayed")
{
	const Sheet sheet;
	const auto edges = sheet.tornEdges();
	CHECK(edges.size() == 2 * Sheet::kColumns);
	for (const auto& edge : edges) {
		const float y = sheet.positions[edge.a].y();
		CHECK((y == 20.0f || y == 30.0f));
		CHECK(sheet.positions[edge.b].y() == y);
	}
}

TEST_CASE("both faces of a flat cloth are frayed")
{
	const Sheet sheet(true);
	CHECK(sheet.tornEdges().size() == 4 * Sheet::kColumns);
}

TEST_CASE("an uncut sheet has no torn edges")
{
	Sheet sheet;
	sheet.torn = sheet.uncut;
	std::fill(sheet.piece.begin(), sheet.piece.end(), std::uint16_t{ 0 });
	CHECK(sheet.tornEdges().empty());
	CHECK(frayTornEdges(sheet.mesh(), kMedium).indices.empty());
}

TEST_CASE("a seam of doubled vertices is not a torn edge")
{
	Sheet sheet;
	sheet.torn = sheet.uncut;
	std::fill(sheet.piece.begin(), sheet.piece.end(), std::uint16_t{ 0 });
	const auto doubled = static_cast<std::uint16_t>(sheet.positions.size());
	sheet.positions.push_back(sheet.positions[8]);
	sheet.uvs.push_back(sheet.uvs[8]);
	sheet.piece.push_back(0);
	std::replace(sheet.uncut.begin(), sheet.uncut.begin() + 6, std::uint16_t{ 8 }, doubled);
	sheet.torn = sheet.uncut;
	CHECK(sheet.tornEdges().empty());
}

TEST_CASE("the fray grows into the gap, lies in the cloth and faces the same way")
{
	for (const bool withBack : { false, true }) {
		const Sheet sheet(withBack);
		const auto fray = frayTornEdges(sheet.mesh(), kMedium);
		REQUIRE(!fray.indices.empty());
		REQUIRE(fray.indices.size() % 3 == 0);
		float up = 0.0f;
		float down = 0.0f;
		for (std::size_t i = 0; i < fray.indices.size(); i += 3) {
			REQUIRE(fray.indices[i] >= sheet.positions.size());
			const auto a = at(sheet, fray, fray.indices[i]);
			const float z = (at(sheet, fray, fray.indices[i + 1]) - a).cross(at(sheet, fray, fray.indices[i + 2]) - a).z();
			(z > 0.0f ? up : down) += std::abs(z);
		}
		CHECK(down == (withBack ? doctest::Approx(up).epsilon(0.3) : doctest::Approx(0.0f)));
		for (const auto& vertex : fray.vertices) {
			CHECK(vertex.position.z() == doctest::Approx(0.0f));
			const bool lower = sheet.positions[vertex.a].y() == 20.0f;
			CHECK((lower ? vertex.position.y() - 20.0f : 30.0f - vertex.position.y()) > -0.6f);
			CHECK(vertex.uv.u == doctest::Approx(vertex.position.x() / 60.0f).epsilon(0.001));
			CHECK(vertex.uv.v == doctest::Approx(vertex.position.y() / 50.0f).epsilon(0.001));
		}
	}
}

TEST_CASE("a second tear leaves the threads of the first where they were")
{
	Sheet sheet;
	const auto before = frayTornEdges(sheet.mesh(), kMedium);
	std::fill(sheet.torn.begin(), sheet.torn.begin() + 6, std::uint16_t{ 0 });
	const auto after = frayTornEdges(sheet.mesh(), kMedium);
	CHECK(after.vertices.size() > before.vertices.size());
	for (const auto& vertex : before.vertices) {
		CHECK(std::any_of(after.vertices.begin(), after.vertices.end(), [&](const auto& other) { return (other.position - vertex.position).length2() == 0.0f; }));
	}
}

TEST_CASE("short threads have the average length asked for")
{
	const Sheet sheet;
	auto options = kMedium;
	options.spacing = 0.1f;
	options.strandShare = 0.0f;
	const auto strips = [&] {
		auto plain = options;
		plain.spacing = 0.0f;
		return frayTornEdges(sheet.mesh(), plain).vertices.size();
	}();
	const auto fray = frayTornEdges(sheet.mesh(), options);
	float total = 0.0f;
	std::size_t threads = 0;
	for (std::size_t v = strips; v + 6 <= fray.vertices.size(); v += 6, ++threads) {
		const auto root = (fray.vertices[v].position + fray.vertices[v + 1].position) / 2;
		const auto tip = (fray.vertices[v + 4].position + fray.vertices[v + 5].position) / 2;
		total += (tip - root).length() - 0.5f;
	}
	REQUIRE(threads > 500);
	CHECK(total / static_cast<float>(threads) == doctest::Approx(1.25f).epsilon(0.1));
}

TEST_CASE("the triangle limit holds and still leaves threads on every edge's strip")
{
	const Sheet sheet;
	auto options = kMedium;
	const auto full = frayTornEdges(sheet.mesh(), options).indices.size() / 3;
	options.spacing = 0.0f;
	const auto strips = frayTornEdges(sheet.mesh(), options).indices.size() / 3;
	options = kMedium;
	options.maxTriangles = static_cast<std::uint32_t>((full + strips) / 2);
	const auto limited = frayTornEdges(sheet.mesh(), options).indices.size() / 3;
	CHECK(limited <= options.maxTriangles);
	CHECK(limited > strips);
	options.maxTriangles = 0;
	CHECK(frayTornEdges(sheet.mesh(), options).indices.empty());
}

TEST_CASE("a depth of zero turns fraying off")
{
	const Sheet sheet;
	auto options = kMedium;
	options.depth = 0.0f;
	CHECK(frayTornEdges(sheet.mesh(), options).vertices.empty());
}

TEST_CASE("no fray is added when no triangles are allowed")
{
	auto options = kMedium;
	options.maxTriangles = 0;
	const auto fray = frayTornEdges(Sheet().mesh(), options);
	CHECK(fray.vertices.empty());
	CHECK(fray.indices.empty());
}

TEST_CASE("blended weights keep the four heaviest bones and the total")
{
	const SkinWeights a{ { 0.4f, 0.3f, 0.2f, 0.1f }, { 1, 2, 3, 4 } };
	const SkinWeights b{ { 0.5f, 0.3f, 0.1f, 0.1f }, { 2, 5, 6, 7 } };
	const auto start = blendWeights(a, b, 0.0f);
	CHECK(start.bones == a.bones);
	CHECK(start.weights[0] == doctest::Approx(0.4f));
	const auto middle = blendWeights(a, b, 0.5f);
	CHECK(middle.bones == std::array<std::uint8_t, 4>{ 2, 1, 5, 3 });
	CHECK(middle.weights[0] + middle.weights[1] + middle.weights[2] + middle.weights[3] == doctest::Approx(1.0f));
}

TEST_CASE("vertices that no triangle uses do not stop the fray")
{
	Sheet sheet;
	const auto expected = frayTornEdges(sheet.mesh(), kMedium);
	const std::size_t used = sheet.positions.size();
	for (std::size_t v = 0; v < used; ++v) {
		sheet.positions.push_back(sheet.positions[v]);
		sheet.uvs.push_back(sheet.uvs[v]);
		sheet.piece.push_back(kNoPiece);
	}
	const auto fray = frayTornEdges(sheet.mesh(), kMedium);
	REQUIRE(!expected.indices.empty());
	REQUIRE(fray.indices.size() == expected.indices.size());
	// The new vertices are numbered after every stored one, used or not.
	CHECK(*std::min_element(fray.indices.begin(), fray.indices.end()) == sheet.positions.size());
	CHECK(*std::max_element(fray.indices.begin(), fray.indices.end()) == sheet.positions.size() + fray.vertices.size() - 1);
}

TEST_CASE("fraying gets shorter towards the closed end of a slit")
{
	for (const bool withBack : { false, true }) {
		const Sheet through(withBack);
		Sheet slit(withBack);
		slit.closeFrom(4);
		REQUIRE(slit.tornEdges().size() == (withBack ? 2 : 1) * (2 * 4 + 1));

		auto options = kMedium;
		options.spacing = 0.0f;
		const auto full = frayTornEdges(through.mesh(), options);
		const auto shorter = frayTornEdges(slit.mesh(), options);
		const auto depthAt = [&](const Fray& fray, float x) {
			float depth = 0.0f;
			for (const auto& vertex : fray.vertices) {
				if (vertex.position.x() == doctest::Approx(x) && slit.positions[vertex.a].y() == 20.0f && slit.positions[vertex.b].y() == 20.0f) {
					depth = std::max(depth, vertex.position.y() - 20.0f);
				}
			}
			return depth;
		};
		CHECK(depthAt(shorter, 0.0f) == doctest::Approx(depthAt(full, 0.0f)));
		CHECK(depthAt(shorter, 10.0f) == doctest::Approx(depthAt(full, 10.0f)));
		CHECK(depthAt(shorter, 30.0f) < depthAt(full, 30.0f));
		CHECK(depthAt(shorter, 40.0f) < depthAt(full, 40.0f) * 0.5f);
		CHECK(depthAt(shorter, 40.0f) > depthAt(full, 40.0f) * 0.2f);
	}
}

TEST_CASE("the closed end of a slit is measured along the tear, on both sides")
{
	Sheet sheet;
	sheet.closeFrom(4);
	const auto mesh = sheet.mesh();
	const auto distances = slitEndDistances(mesh, weldVertices(mesh), sheet.tornEdges(), 25.0f);
	const auto vertex = [](int row, int column) { return static_cast<std::uint32_t>(row * (Sheet::kColumns + 1) + column); };
	for (const int row : { 2, 3 }) {
		CHECK(distances.at(vertex(row, 4)) < 5.0f);
		CHECK(distances.at(vertex(row, 3)) < 10.1f);
		CHECK(distances.at(vertex(row, 2)) > distances.at(vertex(row, 3)));
		CHECK(!distances.contains(vertex(row, 0)));
	}
}

TEST_CASE("a cut that goes right through has no closed end")
{
	Sheet sheet(true);
	for (const auto v : { 14, 14, 21 }) {  // a dropped triangle without any width
		sheet.uncut.push_back(static_cast<std::uint16_t>(v));
		sheet.torn.push_back(0);
	}
	const auto mesh = sheet.mesh();
	CHECK(slitEndDistances(mesh, weldVertices(mesh), sheet.tornEdges(), 1000.0f).empty());
}
