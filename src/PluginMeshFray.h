#pragma once

#include "PluginMeshPieces.h"
#include "PluginVector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <numbers>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hdt::meshsep
{
	struct FrayOptions
	{
		float depth = 0.0f;
		float spacing = 0.0f;
		float width = 0.0f;
		float length = 0.0f;
		float strandShare = 0.0f;
		float strandLength = 0.0f;
		std::uint32_t maxTriangles = 0;
		std::uint32_t seed = 0;
	};

	struct Uv
	{
		float u;
		float v;
	};

	// @brief The mesh as it is torn. Both index lists hold the same triangles; a dropped one is three equal indices in the torn list.
	struct TornMesh
	{
		std::span<const btVector3> positions;
		std::span<const Uv> uvs;
		std::span<const std::uint16_t> piece;
		std::span<const std::uint16_t> uncut;
		std::span<const std::uint16_t> torn;
	};

	struct FrayVertex
	{
		btVector3 position;
		Uv uv;
		// The torn edge's ends, and how far from a to b the vertex sits; the vertex moves with that point.
		std::uint16_t a;
		std::uint16_t b;
		float blend;

		std::uint16_t nearest() const { return blend < 0.5f ? a : b; }
	};

	struct Fray
	{
		std::vector<FrayVertex> vertices;
		std::vector<std::uint16_t> indices;
	};

	struct TornEdge
	{
		std::uint16_t a;
		std::uint16_t b;
		std::uint16_t c;
	};

	class FrayRandom
	{
	public:
		FrayRandom(std::uint32_t a, std::uint32_t b, std::uint32_t seed) :
			m_a(a << 16 | b), m_seed(seed) {}

		float uniform(float min = 0.0f, float max = 1.0f) { return min + (max - min) * hash01(m_a, m_next++, m_seed); }
		float exponential() { return -std::log(1.0f - 0.95f * uniform()); }
		float normal(float deviation)
		{
			const float radius = std::sqrt(2.0f * exponential());
			return deviation * radius * std::cos(2.0f * std::numbers::pi_v<float> * uniform());
		}

	private:
		std::uint32_t m_a;
		std::uint32_t m_next = 0;
		std::uint32_t m_seed;
	};

	// @brief Smooth noise from 0 to 1 that depends on the position alone, so edges that meet get the same value.
	inline float smoothNoise(const btVector3& position, float scale, std::uint32_t seed)
	{
		std::array<std::int32_t, 3> cell;
		std::array<float, 3> part;
		for (int i = 0; i < 3; ++i) {
			const float x = position[i] / scale;
			const float base = std::floor(x);
			cell[i] = static_cast<std::int32_t>(base);
			const float f = x - base;
			part[i] = f * f * (3.0f - 2.0f * f);
		}
		float sum = 0.0f;
		for (int corner = 0; corner < 8; ++corner) {
			float weight = 1.0f;
			std::array<std::uint32_t, 3> at;
			for (int i = 0; i < 3; ++i) {
				const int step = corner >> i & 1;
				weight *= step ? part[i] : 1.0f - part[i];
				at[i] = static_cast<std::uint32_t>(cell[i] + step);
			}
			sum += weight * hash01(at[0] * 73856093u ^ at[1] * 19349663u, at[2], seed);
		}
		return sum;
	}

	// @brief Gives each vertex the number of the first one at its position.
	inline std::vector<std::uint32_t> weldVertices(const TornMesh& mesh)
	{
		constexpr float kWeldScale = 256.0f;
		std::unordered_map<std::uint64_t, std::uint32_t> welded;
		welded.reserve(mesh.positions.size());
		std::vector<std::uint32_t> weld(mesh.positions.size());
		for (std::size_t v = 0; v < weld.size(); ++v) {
			std::uint64_t key = 0;
			for (int i = 0; i < 3; ++i) {
				key = key << 21 | (static_cast<std::uint64_t>(std::llround(mesh.positions[v][i] * kWeldScale)) & 0x1FFFFF);
			}
			weld[v] = welded.try_emplace(key, static_cast<std::uint32_t>(v)).first->second;
		}
		return weld;
	}

	// @brief Edges that end the cloth now and did not before the tear. The two faces of a flat cloth are told apart by where they
	// face, and vertices at one position count as one.
	inline std::vector<TornEdge> findTornEdges(const TornMesh& mesh, std::span<const std::uint32_t> weld)
	{
		const std::size_t triangles = std::min(mesh.uncut.size(), mesh.torn.size()) / 3;
		const auto inMesh = [&](std::size_t t) {
			return std::all_of(&mesh.uncut[t * 3], &mesh.uncut[t * 3] + 3, [&](std::uint16_t v) { return v < weld.size() && v < mesh.piece.size(); });
		};
		const auto kept = [&](std::size_t t) { return mesh.torn[t * 3] != mesh.torn[t * 3 + 1]; };
		const auto pieceOf = [&](std::size_t t) {
			for (int corner = 0; corner < 3; ++corner) {
				if (const auto piece = mesh.piece[mesh.uncut[t * 3 + corner]]; piece != kNoPiece) {
					return piece;
				}
			}
			return kNoPiece;
		};
		const auto edgeKey = [&](std::uint16_t a, std::uint16_t b) {
			const auto [low, high] = std::minmax(weld[a], weld[b]);
			return static_cast<std::uint64_t>(low) << 32 | high;
		};

		// A torn edge has both ends where a triangle was dropped or two pieces meet, which leaves few triangles to compare.
		std::vector<std::uint16_t> pieceAt(weld.size(), kNoPiece);
		std::vector<std::uint8_t> atCut(weld.size(), 0);
		for (std::size_t t = 0; t < triangles; ++t) {
			if (!inMesh(t)) {
				continue;
			}
			const auto piece = pieceOf(t);
			for (int corner = 0; corner < 3; ++corner) {
				const auto at = weld[mesh.uncut[t * 3 + corner]];
				if (!kept(t) || (piece != kNoPiece && pieceAt[at] != kNoPiece && pieceAt[at] != piece)) {
					atCut[at] = 1;
				}
				if (piece != kNoPiece) {
					pieceAt[at] = piece;
				}
			}
		}
		const auto mayBeTorn = [&](std::uint16_t a, std::uint16_t b) { return atCut[weld[a]] && atCut[weld[b]]; };

		std::vector<btVector3> normals(triangles, btVector3(0, 0, 0));
		std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> byEdge;
		for (std::size_t t = 0; t < triangles; ++t) {
			if (!inMesh(t)) {
				continue;
			}
			const auto* v = &mesh.uncut[t * 3];
			if (!mayBeTorn(v[0], v[1]) && !mayBeTorn(v[1], v[2]) && !mayBeTorn(v[2], v[0])) {
				continue;
			}
			normals[t] = (mesh.positions[v[1]] - mesh.positions[v[0]]).cross(mesh.positions[v[2]] - mesh.positions[v[0]]);
			for (int corner = 0; corner < 3; ++corner) {
				if (mayBeTorn(v[corner], v[(corner + 1) % 3])) {
					byEdge[edgeKey(v[corner], v[(corner + 1) % 3])].push_back(static_cast<std::uint32_t>(t));
				}
			}
		}

		std::vector<TornEdge> edges;
		for (std::size_t t = 0; t < triangles; ++t) {
			if (normals[t].length2() <= kMinVectorLength2 || !kept(t)) {
				continue;
			}
			const auto* v = &mesh.uncut[t * 3];
			for (int corner = 0; corner < 3; ++corner) {
				const TornEdge edge{ v[corner], v[(corner + 1) % 3], v[(corner + 2) % 3] };
				if (!mayBeTorn(edge.a, edge.b)) {
					continue;
				}
				bool joined = false;
				bool joinedBefore = false;
				for (const auto other : byEdge[edgeKey(edge.a, edge.b)]) {
					if (other == t || normals[t].dot(normals[other]) <= 0.0f) {
						continue;
					}
					joinedBefore = true;
					const auto piece = pieceOf(t);
					const auto otherPiece = pieceOf(other);
					joined |= kept(other) && (piece == otherPiece || piece == kNoPiece || otherPiece == kNoPiece);
				}
				if (joinedBefore && !joined) {
					edges.push_back(edge);
				}
			}
		}
		return edges;
	}

	// @brief How far each welded vertex is from the closed end of its slit: half of how much longer the way along the tear to the
	// other side is than the way across. Leaves out vertices beyond reach and cuts that go right through.
	inline std::unordered_map<std::uint32_t, float> slitEndDistances(const TornMesh& mesh, std::span<const std::uint32_t> weld, std::span<const TornEdge> edges, float reach)
	{
		using Step = std::pair<float, std::uint32_t>;
		const auto between = [&](std::uint32_t a, std::uint32_t b) { return (mesh.positions[b] - mesh.positions[a]).length(); };
		std::unordered_map<std::uint32_t, std::vector<Step>> along;
		std::vector<std::pair<int, int>> links;
		for (const auto& edge : edges) {
			const auto a = weld[edge.a];
			const auto b = weld[edge.b];
			along[a].push_back({ between(a, b), b });
			along[b].push_back({ between(a, b), a });
			links.emplace_back(static_cast<int>(a), static_cast<int>(b));
		}
		const auto side = connectedGroups(weld.size(), links);
		// A dropped triangle reaches from one side of the tear to the other. Where the cut goes right through, no edges join the two.
		std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> across;
		const std::size_t corners = std::min(mesh.uncut.size(), mesh.torn.size()) / 3 * 3;
		for (std::size_t t = 0; t < corners; t += 3) {
			if (mesh.torn[t] != mesh.torn[t + 1]) {
				continue;
			}
			for (std::size_t corner = 0; corner < 3; ++corner) {
				const auto first = mesh.uncut[t + corner];
				const auto second = mesh.uncut[t + (corner + 1) % 3];
				if (first >= weld.size() || second >= weld.size()) {
					continue;
				}
				const auto a = weld[first];
				const auto b = weld[second];
				const auto from = along.find(a);
				if (a != b && side[a] == side[b] && from != along.end() && along.contains(b) &&
					std::none_of(from->second.begin(), from->second.end(), [b](const Step& step) { return step.second == b; })) {
					across[a].push_back(b);
				}
			}
		}

		struct Walked
		{
			float length;
			std::uint32_t from;
		};
		struct Next
		{
			float length;
			std::uint32_t at;
			std::uint32_t from;

			bool operator>(const Next& other) const { return length > other.length; }
		};
		std::unordered_map<std::uint32_t, float> distances;
		std::unordered_map<std::uint32_t, Walked> walked;
		for (const auto& [start, opposite] : across) {
			float limit = 0.0f;
			for (const auto end : opposite) {
				limit = std::max(limit, between(start, end) + 2.0f * reach);
			}
			walked.clear();
			std::priority_queue<Next, std::vector<Next>, std::greater<>> next;
			next.push({ 0.0f, start, start });
			while (!next.empty() && next.top().length <= limit) {
				const auto [length, at, from] = next.top();
				next.pop();
				if (walked.try_emplace(at, Walked{ length, from }).second) {
					for (const auto& [step, to] : along.at(at)) {
						next.push({ length + step, to, at });
					}
				}
			}
			for (const auto end : opposite) {
				const auto reached = walked.find(end);
				if (reached == walked.end()) {
					continue;
				}
				const float distance = (reached->second.length - between(start, end)) * 0.5f;
				if (distance > reach) {
					continue;
				}
				// The whole way there lies between these two and the closed end.
				for (auto at = end;; at = walked.at(at).from) {
					const auto known = distances.try_emplace(at, distance).first;
					known->second = std::min(known->second, distance);
					if (at == start) {
						break;
					}
				}
			}
		}
		return distances;
	}

	// @brief Builds a ragged strip and loose threads along every torn edge, in the plane of the triangle the edge belongs to.
	class FrayBuilder
	{
	public:
		FrayBuilder(const TornMesh& mesh, const FrayOptions& options) :
			m_mesh(mesh), m_options(options) {}

		Fray build()
		{
			std::vector<Edge> edges;
			float totalLength = 0.0f;
			const auto weld = weldVertices(m_mesh);
			const auto tornEdges = findTornEdges(m_mesh, weld);
			const float reach = m_options.depth * kSlitEndReach;
			const auto slitEnds = slitEndDistances(m_mesh, weld, tornEdges, reach);
			const auto shareAt = [&](std::uint16_t vertex) {
				const auto found = slitEnds.find(weld[vertex]);
				return found == slitEnds.end() ? 1.0f : std::lerp(kSlitEndShare, 1.0f, std::min(found->second / reach, 1.0f));
			};
			for (const auto& torn : tornEdges) {
				if (Edge edge; layOut(torn, edge)) {
					edge.shareA = shareAt(torn.a);
					edge.shareB = shareAt(torn.b);
					totalLength += edge.length;
					edges.push_back(edge);
				}
			}
			for (const auto& edge : edges) {
				addStrip(edge);
			}
			if (m_options.spacing <= 0.0f || m_options.width <= 0.0f) {
				return std::move(m_fray);
			}
			const float perThread = 2.0f * std::lerp(static_cast<float>(kFuzzSegments), static_cast<float>(kStrandSegments), m_options.strandShare);
			const float wanted = totalLength / m_options.spacing * perThread;
			const float room = static_cast<float>(m_options.maxTriangles) - static_cast<float>(m_fray.indices.size() / 3);
			const float keep = wanted > room ? std::max(room, 0.0f) / wanted : 1.0f;
			for (const auto& edge : edges) {
				addThreads(edge, keep);
			}
			return std::move(m_fray);
		}

	private:
		static constexpr int kFuzzSegments = 2;
		static constexpr int kStrandSegments = 5;
		static constexpr float kMinStripStep = 0.25f;
		static constexpr float kThreadSink = 0.5f;
		static constexpr float kSlitEndShare = 0.25f;  // how much of the fray is left where a slit closes
		static constexpr float kSlitEndReach = 6.0f;   // in fray depths
		static constexpr float kFuzzScale = 0.594f;    // makes the mean of two exponential() draws 1

		struct Edge
		{
			TornEdge torn;
			float length;
			btVector3 along;
			btVector3 normal;
			btVector3 outward;  // the weave direction that leaves the cloth most directly
			btVector3 uPerUnit;
			btVector3 vPerUnit;
			float shareA;
			float shareB;

			float share(float s) const { return std::lerp(shareA, shareB, std::clamp(s / length, 0.0f, 1.0f)); }
		};

		const TornMesh& m_mesh;
		const FrayOptions& m_options;
		Fray m_fray;

		bool layOut(const TornEdge& torn, Edge& out) const
		{
			const auto& a = m_mesh.positions[torn.a];
			const btVector3 ab = m_mesh.positions[torn.b] - a;
			const btVector3 ac = m_mesh.positions[torn.c] - a;
			const btVector3 normal = ab.cross(ac);
			const float area2 = normal.length2();
			if (ab.length2() <= kMinVectorLength2 || area2 <= kMinVectorLength2) {
				return false;
			}
			out.torn = torn;
			out.length = ab.length();
			out.along = ab / out.length;
			out.normal = normal / std::sqrt(area2);
			const btVector3 away = out.along.cross(out.normal);

			const auto& uvA = m_mesh.uvs[torn.a];
			const auto& uvB = m_mesh.uvs[torn.b];
			const auto& uvC = m_mesh.uvs[torn.c];
			const btVector3 perB = ac.cross(normal) / area2;
			const btVector3 perC = normal.cross(ab) / area2;
			out.uPerUnit = perB * (uvB.u - uvA.u) + perC * (uvC.u - uvA.u);
			out.vPerUnit = perB * (uvB.v - uvA.v) + perC * (uvC.v - uvA.v);

			out.outward = away;
			float best = 0.0f;
			// Along a thread one texture coordinate stays the same, so threads run at right angles to the other one's gradient.
			for (const auto& gradient : { out.uPerUnit, out.vPerUnit }) {
				if (gradient.length2() <= 0.0f) {
					continue;
				}
				const btVector3 weave = out.normal.cross(gradient).normalized();
				const float leaves = weave.dot(away);
				if (std::abs(leaves) > best) {
					best = std::abs(leaves);
					out.outward = leaves < 0.0f ? -weave : weave;
				}
			}
			return true;
		}

		btVector3 onEdge(const Edge& edge, float s) const { return m_mesh.positions[edge.torn.a] + edge.along * s; }

		float raggedDepth(const btVector3& position) const
		{
			const float coarse = smoothNoise(position, m_options.depth * 2.7f, m_options.seed);
			const float fine = smoothNoise(position, m_options.depth * 0.65f, m_options.seed + 1);
			return m_options.depth * (0.15f + 0.55f * std::pow(coarse, 1.6f) + 0.3f * coarse * fine);
		}

		bool fits(std::size_t vertices, std::size_t triangles) const
		{
			return m_mesh.positions.size() + m_fray.vertices.size() + vertices <= 0xFFFF && m_fray.indices.size() / 3 + triangles <= m_options.maxTriangles;
		}

		void addVertex(const Edge& edge, float s, const btVector3& position)
		{
			const btVector3 offset = position - m_mesh.positions[edge.torn.a];
			const auto& uv = m_mesh.uvs[edge.torn.a];
			m_fray.vertices.push_back({ position, { uv.u + offset.dot(edge.uPerUnit), uv.v + offset.dot(edge.vPerUnit) }, edge.torn.a, edge.torn.b,
				std::clamp(s / edge.length, 0.0f, 1.0f) });
		}

		// Joins the last rungs + 1 pairs of vertices into a band that faces the way the cloth does.
		void addBand(int rungs)
		{
			const auto first = static_cast<std::uint16_t>(m_mesh.positions.size() + m_fray.vertices.size() - (rungs + 1) * 2);
			for (int i = 0; i < rungs; ++i) {
				for (const int corner : { 0, 1, 2, 2, 1, 3 }) {
					m_fray.indices.push_back(static_cast<std::uint16_t>(first + i * 2 + corner));
				}
			}
		}

		void addStrip(const Edge& edge)
		{
			const float step = std::max(m_options.depth * 0.5f, kMinStripStep);
			const int steps = std::clamp(static_cast<int>(std::lround(edge.length / step)), 1, 0x7FFF);
			if (!fits((steps + 1) * 2, steps * 2)) {
				return;
			}
			for (int i = 0; i <= steps; ++i) {
				const float s = edge.length * static_cast<float>(i) / static_cast<float>(steps);
				const btVector3 root = onEdge(edge, s);
				addVertex(edge, s, root);
				addVertex(edge, s, root + edge.outward * (raggedDepth(root) * edge.share(s)));
			}
			addBand(steps);
		}

		void addThreads(const Edge& edge, float keep)
		{
			FrayRandom random(edge.torn.a, edge.torn.b, m_options.seed);
			for (float s = random.uniform(0.0f, m_options.spacing); s < edge.length; s += m_options.spacing * random.uniform(0.5f, 1.5f)) {
				const bool kept = random.uniform() < keep;
				const bool strand = random.uniform() < m_options.strandShare;
				const float length = edge.share(s) * (strand ? m_options.strandLength * random.uniform(0.4f, 1.0f) : m_options.length * kFuzzScale * (random.exponential() + random.exponential()));
				const btVector3 direction = (edge.outward + edge.along * random.normal(0.16f)).normalized();
				const btVector3 side = direction.cross(edge.normal);
				const float halfWidth = m_options.width * 0.5f * random.uniform(0.75f, 1.2f);
				const float curl = random.normal(0.22f) * length;
				const float wave = random.normal(0.07f) * length;
				const float phase = random.uniform(0.0f, 2.0f * std::numbers::pi_v<float>);
				const int segments = strand ? kStrandSegments : kFuzzSegments;
				if (!kept || !fits((segments + 1) * 2, segments * 2)) {
					continue;
				}
				const btVector3 edgePoint = onEdge(edge, s);
				const btVector3 root = edgePoint + edge.outward * (raggedDepth(edgePoint) * edge.share(s));
				const auto centre = [&](int i) {
					if (i == 0) {
						return root - direction * kThreadSink;
					}
					const float t = static_cast<float>(i) / static_cast<float>(segments);
					return root + direction * (length * t) + side * (curl * t * t + wave * (std::sin(5.0f * t + phase) - std::sin(phase)));
				};
				for (int i = 0; i <= segments; ++i) {
					const btVector3 run = centre(std::min(i + 1, segments)) - centre(std::max(i - 1, 0));
					const btVector3 across = run.length2() > kMinVectorLength2 ? run.normalized().cross(edge.normal) : side;
					const float taper = i == segments ? 0.25f : i == segments - 1 ? 0.8f :
					                                                                1.0f;
					addVertex(edge, s, centre(i) - across * (halfWidth * taper));
					addVertex(edge, s, centre(i) + across * (halfWidth * taper));
				}
				addBand(segments);
			}
		}
	};

	inline Fray frayTornEdges(const TornMesh& mesh, const FrayOptions& options)
	{
		if (options.depth <= 0.0f || options.maxTriangles == 0 || mesh.uvs.size() != mesh.positions.size()) {
			return {};
		}
		return FrayBuilder(mesh, options).build();
	}

	// @brief Weights of a point between two vertices: the four heaviest bones of both, scaled so that no weight is lost.
	inline SkinWeights blendWeights(const SkinWeights& a, const SkinWeights& b, float blend)
	{
		std::array<std::pair<float, std::uint8_t>, 8> merged{};
		std::size_t used = 0;
		float total = 0.0f;
		const auto add = [&](const SkinWeights& from, float share) {
			for (std::size_t k = 0; k < from.weights.size(); ++k) {
				const float weight = from.weights[k] * share;
				if (weight <= 0.0f) {
					continue;
				}
				total += weight;
				const auto end = merged.begin() + used;
				const auto found = std::find_if(merged.begin(), end, [&](const auto& entry) { return entry.second == from.bones[k]; });
				if (found == end) {
					merged[used++] = { weight, from.bones[k] };
				} else {
					found->first += weight;
				}
			}
		};
		add(a, 1.0f - blend);
		add(b, blend);
		std::sort(merged.begin(), merged.begin() + used, [](const auto& x, const auto& y) { return x.first > y.first; });
		SkinWeights out;
		float kept = 0.0f;
		for (std::size_t k = 0; k < std::min(used, out.weights.size()); ++k) {
			kept += merged[k].first;
		}
		for (std::size_t k = 0; k < std::min(used, out.weights.size()); ++k) {
			out.weights[k] = merged[k].first * total / kept;
			out.bones[k] = merged[k].second;
		}
		return out;
	}
}
