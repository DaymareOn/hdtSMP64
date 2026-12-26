#include "PluginMeshSeparation.h"

#include "NetImmerseUtils.h"
#include "Profiling.h"
#include "hdtSkyrimSystem.h"

#include <DirectXPackedVector.h>
#include <wrl/client.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <memory>

namespace hdt::meshsep
{
	namespace
	{
		using Vertex = RE::BSGraphics::Vertex;
		using Partition = RE::NiSkinPartition::Partition;
		using DirectX::PackedVector::XMConvertFloatToHalf;
		using DirectX::PackedVector::XMConvertHalfToFloat;
		using Microsoft::WRL::ComPtr;

		constexpr int kRetiredFrames = 4;

		struct RetiredMesh
		{
			RE::NiPointer<RE::NiSkinPartition> partition;
			int framesRemaining = kRetiredFrames;
		};

		std::vector<RetiredMesh>& retiredMeshes()
		{
			// Never destroyed: at process exit the game's allocator may already be gone.
			static auto& meshes = *new std::vector<RetiredMesh>;
			return meshes;
		}

		void retire(RE::NiPointer<RE::NiSkinPartition>&& partition)
		{
			if (partition) {
				retiredMeshes().push_back({ std::move(partition) });
			}
		}

		struct VertexLayout
		{
			explicit VertexLayout(const Partition& partition) :
				desc(partition.vertexDesc), size(desc.GetSize()), boneOffset(desc.GetAttributeOffset(Vertex::VA_SKINNING)), bonesPerVertex(std::min<std::size_t>(partition.bonesPerVertex, kBonesPerVertex))
			{}

			SkinWeights weights(const std::uint8_t* vertex) const
			{
				const auto& data = *reinterpret_cast<const SkyrimSystem::BoneData*>(vertex + boneOffset);
				SkinWeights out;
				for (std::size_t k = 0; k < bonesPerVertex; ++k) {
					out.weights[k] = std::max(0.0f, XMConvertHalfToFloat(data.boneWeights[k]));
					out.bones[k] = data.boneIndices[k];
				}
				return out;
			}

			void setWeights(std::uint8_t* vertex, const SkinWeights& weights) const
			{
				auto& data = *reinterpret_cast<SkyrimSystem::BoneData*>(vertex + boneOffset);
				for (std::size_t k = 0; k < kBonesPerVertex; ++k) {
					data.boneWeights[k] = XMConvertFloatToHalf(weights.weights[k]);
					data.boneIndices[k] = weights.bones[k];
				}
			}

			RE::BSGraphics::VertexDesc desc;
			std::size_t size;
			std::size_t boneOffset;
			std::size_t bonesPerVertex;
		};

		struct CutMesh
		{
			// For each of the shape's own bones: its index among the cloth's bones and its group, or -1.
			std::vector<int> bone;
			std::vector<int> group;
			// For each vertex.
			std::vector<std::uint16_t> piece;
			std::vector<std::uint8_t> dominant;
			// The mesh to draw. No vertex data means that the original is shared.
			std::vector<std::uint16_t> indices;
			std::vector<std::uint8_t> vertexData;
			std::vector<std::uint16_t> frayOrigins;  // for each vertex the frayed edge added, the edge vertex it copies
		};

		void collectShapes(RE::NiAVObject* object, std::vector<RE::BSTriShape*>& out)
		{
			if (!object) {
				return;
			}
			if (auto* shape = castBSTriShape(object); shape && shape->GetGeometryRuntimeData().skinInstance) {
				out.push_back(shape);
			}
			if (auto* node = object->AsNode()) {
				for (auto& child : node->GetChildren()) {
					collectShapes(child.get(), out);
				}
			}
		}

		// Returns false when the shape has no bone of the cloth.
		bool findBones(const RE::NiSkinInstance& skin, const ClothBones& cloth, CutMesh& mesh)
		{
			const std::uint32_t count = skin.skinData && skin.bones ? skin.skinData->GetBoneCount() : 0;
			mesh.bone.assign(count, -1);
			mesh.group.assign(count, -1);
			bool any = false;
			for (std::uint32_t i = 0; i < count; ++i) {
				const auto* node = skin.bones[i];
				if (const auto found = node ? cloth.byName.find(node->name) : cloth.byName.end(); found != cloth.byName.end()) {
					mesh.bone[i] = found->second;
					mesh.group[i] = cloth.group[found->second];
					any = true;
				}
			}
			return any;
		}

		bool apart(const CutMesh& mesh, const ClothBones& cloth, std::uint8_t a, std::uint8_t b)
		{
			if (a == b || a >= mesh.bone.size() || b >= mesh.bone.size() || mesh.bone[a] < 0 || mesh.bone[b] < 0) {
				return false;
			}
			return mesh.group[a] != mesh.group[b] || cloth.tornPairs.contains(pairKey(mesh.bone[a], mesh.bone[b]));
		}

		void assignPieces(const VertexLayout& layout, const std::uint8_t* vertices, std::uint32_t count, const Options& options, CutMesh& mesh)
		{
			mesh.piece.assign(count, kNoPiece);
			mesh.dominant.assign(count, kNoBone);
			for (std::uint32_t v = 0; v < count; ++v) {
				const auto skin = layout.weights(vertices + v * layout.size);
				std::array<float, kBonesPerVertex> sums{};
				float heaviest = 0.0f;
				float best = -1.0f;
				for (std::size_t k = 0; k < kBonesPerVertex; ++k) {
					const auto local = skin.bones[k];
					if (skin.weights[k] <= 0.0f || local >= mesh.group.size() || mesh.group[local] < 0) {
						continue;
					}
					if (skin.weights[k] > heaviest) {
						heaviest = skin.weights[k];
						mesh.dominant[v] = local;
					}
					for (std::size_t other = 0; other < kBonesPerVertex; ++other) {
						if (skin.bones[other] < mesh.group.size() && mesh.group[skin.bones[other]] == mesh.group[local]) {
							sums[k] += skin.weights[other];
						}
					}
					const auto group = static_cast<std::uint32_t>(mesh.group[local]);
					const float score = sums[k] + (hash01(v, group, options.seed) * 2.0f - 1.0f) * options.noise;
					if (score > best) {
						best = score;
						mesh.piece[v] = static_cast<std::uint16_t>(group);
					}
				}
			}
		}

		void settlePieces(const VertexLayout& layout, const std::uint8_t* vertices, CutMesh& mesh)
		{
			for (std::size_t v = 0; v < mesh.piece.size(); ++v) {
				const auto skin = layout.weights(vertices + v * layout.size);
				settlePiece(skin.bones, skin.weights, mesh.group, mesh.dominant[v], mesh.piece[v]);
			}
		}

		void splitVertexWeights(const VertexLayout& layout, const std::uint8_t* vertices, const ClothBones& cloth, CutMesh& mesh)
		{
			std::vector<std::uint8_t> data(vertices, vertices + mesh.piece.size() * layout.size);
			bool changed = false;
			for (std::size_t v = 0; v < mesh.piece.size(); ++v) {
				if (mesh.piece[v] == kNoPiece) {
					continue;
				}
				auto* vertex = data.data() + v * layout.size;
				auto skin = layout.weights(vertex);
				float total = 0.0f;
				float kept = 0.0f;
				for (std::size_t k = 0; k < kBonesPerVertex; ++k) {
					total += skin.weights[k];
					const auto local = skin.bones[k];
					const int group = local < mesh.group.size() ? mesh.group[local] : -1;
					if (group >= 0 && (group != mesh.piece[v] || apart(mesh, cloth, mesh.dominant[v], local))) {
						skin.weights[k] = 0.0f;
					}
					kept += skin.weights[k];
				}
				if (kept <= 0.0f || kept >= total) {
					continue;
				}
				for (auto& weight : skin.weights) {
					weight *= total / kept;
				}
				layout.setWeights(vertex, skin);
				changed = true;
			}
			if (changed) {
				mesh.vertexData = std::move(data);
			}
		}

		// Collapses the triangles that span two pieces. Returns whether there were any.
		bool dropSpanning(const RE::NiSkinPartition& source, const ClothBones& cloth, CutMesh& mesh)
		{
			bool dropped = false;
			for (std::uint32_t p = 0; p < source.partitions.size(); ++p) {
				const auto& partition = source.partitions[p];
				const auto* indices = partition.buffData ? partition.buffData->rawIndexData : nullptr;
				for (std::size_t t = 0; indices && t < partition.triangles; ++t) {
					const std::span<const std::uint16_t, 3> corners(indices + t * 3, 3);
					bool spans = false;
					for (int corner = 0; corner < 3 && !spans; ++corner) {
						const auto a = corners[corner];
						const auto b = corners[(corner + 1) % 3];
						if (a < mesh.piece.size() && b < mesh.piece.size() && mesh.piece[a] != kNoPiece && mesh.piece[b] != kNoPiece) {
							spans = mesh.piece[a] != mesh.piece[b] || apart(mesh, cloth, mesh.dominant[a], mesh.dominant[b]);
						}
					}
					dropped |= spans;
					for (const auto vertex : corners) {
						mesh.indices.push_back(spans ? 0 : vertex);
					}
				}
			}
			return dropped;
		}

		// Why the shape's mesh cannot be replaced, or null when it can.
		const char* findBlocker(const RE::BSTriShape& shape, const RE::NiSkinPartition& source)
		{
			const auto& partition = source.partitions[0];
			const auto* buffer = partition.buffData;
			if (source.partitions.size() != 1 || source.numPartitions != 1) {
				return "it has several skin partitions";
			}
			if (shape.GetType().get() != RE::BSGeometry::Type::kTriShape) {
				return "it is not a plain triangle shape";
			}
			if (partition.strips != 0 || partition.triangles == 0 || !buffer->rawIndexData || !buffer->indexBuffer || !buffer->vertexBuffer || source.vertexCount >= 0x10000) {
				return "its buffers cannot be copied";
			}
			return nullptr;
		}

		// Appends the frayed edge to the shape's own vertex copy and index list.
		void addFray(const RE::NiSkinPartition& source, const VertexLayout& layout, const FrayOptions& options, CutMesh& mesh)
		{
			HDT_ZONE("addFray");
			const auto& partition = source.partitions[0];
			const std::size_t count = mesh.piece.size();
			if (options.depth <= 0.0f || !layout.desc.HasFlag(Vertex::VF_VERTEX) || !layout.desc.HasFlag(Vertex::VF_UV)) {
				return;
			}
			const std::uint32_t uvOffset = layout.desc.GetAttributeOffset(Vertex::VA_TEXCOORD0);
			const std::uint8_t* block = mesh.vertexData.empty() ? partition.buffData->rawVertexData : mesh.vertexData.data();

			std::vector<btVector3> positions(count);
			std::vector<Uv> uvs(count);
			for (std::size_t v = 0; v < count; ++v) {
				const auto* vertex = block + v * layout.size;
				const auto* position = reinterpret_cast<const float*>(vertex);
				const auto* uv = reinterpret_cast<const std::uint16_t*>(vertex + uvOffset);
				positions[v].setValue(position[0], position[1], position[2]);
				uvs[v] = { XMConvertHalfToFloat(uv[0]), XMConvertHalfToFloat(uv[1]) };
			}
			const Fray fray = frayTornEdges({ positions, uvs, mesh.piece, { partition.buffData->rawIndexData, mesh.indices.size() }, mesh.indices }, options);
			if (fray.indices.empty() || (mesh.indices.size() + fray.indices.size()) / 3 > 0xFFFF) {
				return;
			}

			std::vector<std::uint8_t> data((count + fray.vertices.size()) * layout.size);
			std::memcpy(data.data(), block, count * layout.size);
			auto* target = data.data() + count * layout.size;
			for (const auto& vertex : fray.vertices) {
				std::memcpy(target, block + vertex.nearest() * layout.size, layout.size);
				auto* position = reinterpret_cast<float*>(target);
				position[0] = vertex.position.x();
				position[1] = vertex.position.y();
				position[2] = vertex.position.z();
				auto* uv = reinterpret_cast<std::uint16_t*>(target + uvOffset);
				uv[0] = XMConvertFloatToHalf(vertex.uv.u);
				uv[1] = XMConvertFloatToHalf(vertex.uv.v);
				layout.setWeights(target, blendWeights(layout.weights(block + vertex.a * layout.size), layout.weights(block + vertex.b * layout.size), vertex.blend));
				mesh.frayOrigins.push_back(vertex.nearest());
				target += layout.size;
			}
			mesh.vertexData = std::move(data);
			mesh.indices.insert(mesh.indices.end(), fray.indices.begin(), fray.indices.end());
		}

		struct GameFree
		{
			void operator()(void* memory) const { RE::free(memory); }
		};

		template <class T>
		using GamePtr = std::unique_ptr<T, GameFree>;

		template <class T>
		GamePtr<T> copyToGame(const void* source, std::size_t bytes)
		{
			GamePtr<T> copy(static_cast<T*>(RE::malloc(bytes)));
			if (copy) {
				std::memcpy(copy.get(), source, bytes);
			}
			return copy;
		}

		// Copies an array that has perVertex values for each vertex, then repeats those of the added ones. Returns false when memory
		// runs out.
		template <class T>
		bool copyPerVertex(const T* source, std::size_t vertices, std::size_t perVertex, std::span<const std::uint16_t> added, T*& out)
		{
			out = nullptr;
			if (!source || vertices * perVertex == 0) {
				return true;
			}
			std::vector<T> values(source, source + vertices * perVertex);
			for (const auto slot : added) {
				values.insert(values.end(), source + slot * perVertex, source + (slot + 1) * perVertex);
			}
			out = copyToGame<T>(values.data(), values.size() * sizeof(T)).release();
			return out != nullptr;
		}

		ComPtr<::ID3D11Buffer> createBuffer(::ID3D11Device& device, UINT bind, const void* data, std::size_t bytes)
		{
			D3D11_BUFFER_DESC desc{};
			desc.ByteWidth = static_cast<UINT>(bytes);
			desc.Usage = D3D11_USAGE_DEFAULT;
			desc.BindFlags = bind;
			D3D11_SUBRESOURCE_DATA initial{};
			initial.pSysMem = data;
			ComPtr<::ID3D11Buffer> buffer;
			return SUCCEEDED(device.CreateBuffer(&desc, &initial, &buffer)) ? buffer : nullptr;
		}

		RE::BSGraphics::TriShape* createTriShape(const RE::NiSkinPartition& source, const VertexLayout& layout, const CutMesh& mesh)
		{
			auto* device = reinterpret_cast<::ID3D11Device*>(RE::BSGraphics::Renderer::GetDevice());
			if (!device) {
				return nullptr;
			}
			const auto& original = *source.partitions[0].buffData;
			const std::size_t indexBytes = mesh.indices.size() * sizeof(std::uint16_t);
			const bool ownVertices = !mesh.vertexData.empty();
			const void* vertices = ownVertices ? mesh.vertexData.data() : original.rawVertexData;
			const std::size_t vertexBytes = ownVertices ? mesh.vertexData.size() : source.vertexCount * layout.size;

			auto indexBuffer = createBuffer(*device, D3D11_BIND_INDEX_BUFFER, mesh.indices.data(), indexBytes);
			ComPtr<::ID3D11Buffer> vertexBuffer = ownVertices ? createBuffer(*device, D3D11_BIND_VERTEX_BUFFER, vertices, vertexBytes) :
			                                                    reinterpret_cast<::ID3D11Buffer*>(original.vertexBuffer);
			auto rawVertices = copyToGame<std::uint8_t>(vertices, vertexBytes);
			auto rawIndices = copyToGame<std::uint16_t>(mesh.indices.data(), indexBytes);
			auto triShape = copyToGame<RE::BSGraphics::TriShape>(&original, sizeof(original));
			if (!indexBuffer || !vertexBuffer || !rawVertices || !rawIndices || !triShape) {
				return nullptr;
			}
			triShape->vertexBuffer = reinterpret_cast<RE::ID3D11Buffer*>(vertexBuffer.Detach());
			triShape->indexBuffer = reinterpret_cast<RE::ID3D11Buffer*>(indexBuffer.Detach());
			triShape->vertexDesc = layout.desc;
			triShape->refCount = 1;
			triShape->rawVertexData = rawVertices.release();
			triShape->rawIndexData = rawIndices.release();
			return triShape.release();
		}

		bool fillPartition(const RE::NiSkinPartition& source, const VertexLayout& layout, const CutMesh& mesh, Partition& target)
		{
			const auto& original = source.partitions[0];
			std::memcpy(&target, &original, sizeof(target));
			target.bones = nullptr;
			target.weights = nullptr;
			target.vertexMap = nullptr;
			target.bonePalette = nullptr;
			target.triList = nullptr;
			target.stripLengths = nullptr;
			target.buffData = nullptr;
			// The partition's arrays hold only the vertices that triangles use; the vertex buffer may hold more.
			const std::size_t vertices = original.vertices;
			const auto added = partitionSlots({ original.vertexMap, original.vertexMap ? vertices : 0 }, vertices, mesh.frayOrigins);
			if (added.size() != mesh.frayOrigins.size() ||
				!copyPerVertex(original.weights, vertices, original.bonesPerVertex, added, target.weights) ||
				!copyPerVertex(original.bonePalette, vertices, original.bonesPerVertex, added, target.bonePalette) ||
				!copyPerVertex(original.vertexMap, vertices, 1, added, target.vertexMap)) {
				return false;
			}
			for (std::size_t i = 0; target.vertexMap && i < mesh.frayOrigins.size(); ++i) {
				target.vertexMap[vertices + i] = static_cast<std::uint16_t>(source.vertexCount + i);
			}
			if (original.bones && original.numBones && !(target.bones = copyToGame<std::uint16_t>(original.bones, original.numBones * sizeof(std::uint16_t)).release())) {
				return false;
			}
			if (original.triList && !(target.triList = copyToGame<std::uint16_t>(mesh.indices.data(), mesh.indices.size() * sizeof(std::uint16_t)).release())) {
				return false;
			}
			target.vertices = static_cast<std::uint16_t>(vertices + mesh.frayOrigins.size());
			target.triangles = static_cast<std::uint16_t>(mesh.indices.size() / 3);
			target.buffData = createTriShape(source, layout, mesh);
			return target.buffData != nullptr;
		}

		RE::NiPointer<RE::NiSkinPartition> buildCopy(const RE::NiSkinPartition& source, const VertexLayout& layout, const CutMesh& mesh)
		{
			// The game deletes the partition array with delete[], which expects the element count in front of it.
			GamePtr<std::uint8_t> block(static_cast<std::uint8_t*>(RE::malloc(sizeof(std::size_t) + sizeof(Partition))));
			auto copy = copyToGame<RE::NiSkinPartition>(&source, sizeof(RE::NiSkinPartition));
			if (!block || !copy) {
				return {};
			}
			*reinterpret_cast<std::size_t*>(block.get()) = 1;
			auto* partition = reinterpret_cast<Partition*>(block.get() + sizeof(std::size_t));
			if (!fillPartition(source, layout, mesh, *partition)) {
				for (void* array : { static_cast<void*>(partition->bones), static_cast<void*>(partition->weights), static_cast<void*>(partition->vertexMap),
						 static_cast<void*>(partition->bonePalette), static_cast<void*>(partition->triList) }) {
					if (array) {
						RE::free(array);
					}
				}
				return {};
			}
			*reinterpret_cast<Partition**>(&copy->partitions) = partition;
			block.release();
			copy->_refCount = 0;
			copy->_pad0C = 0;
			copy->vertexCount += static_cast<std::uint32_t>(mesh.frayOrigins.size());
			return RE::NiPointer<RE::NiSkinPartition>(copy.release());
		}

		bool separateShape(RE::BSTriShape& shape, const ClothBones& cloth, const Options& options, std::vector<AppliedShape>& applied)
		{
			HDT_ZONE("separateShape");
			const auto started = std::chrono::steady_clock::now();
			auto* skin = shape.GetGeometryRuntimeData().skinInstance.get();
			CutMesh mesh;
			if (!skin->skinPartition || !findBones(*skin, cloth, mesh)) {
				return true;
			}
			const auto record = std::find_if(applied.begin(), applied.end(), [&](const auto& entry) { return entry.shape.get() == &shape; });
			const bool repeat = record != applied.end();
			if (repeat && (record->skinInstance.get() != skin || record->current != skin->skinPartition)) {
				logger::warn("cannot separate {}: something else replaced its mesh", shape.name.c_str());
				return false;
			}
			const RE::NiPointer<RE::NiSkinPartition> source = repeat ? record->original : skin->skinPartition;
			const auto* first = source->partitions.size() ? &source->partitions[0] : nullptr;
			if (!first || !first->buffData || !first->buffData->rawVertexData || !first->vertexDesc.HasFlag(Vertex::VF_SKINNED)) {
				logger::warn("cannot separate {}: it has no readable vertices", shape.name.c_str());
				return false;
			}
			const VertexLayout layout(*first);
			const auto* vertices = first->buffData->rawVertexData;
			const char* blocker = findBlocker(shape, *source);
			assignPieces(layout, vertices, source->vertexCount, options, mesh);
			if (!blocker) {
				smoothPieces(mesh.piece, { first->buffData->rawIndexData, first->triangles * std::size_t{ 3 } }, options.smoothing);
			}
			settlePieces(layout, vertices, mesh);
			const bool dropped = dropSpanning(*source, cloth, mesh);
			if (options.splitWeights) {
				splitVertexWeights(layout, vertices, cloth, mesh);
			}
			if (!dropped && mesh.vertexData.empty() && !repeat) {
				return true;
			}
			if (blocker) {
				logger::warn("cannot separate {}: {}", shape.name.c_str(), blocker);
				return false;
			}
			addFray(*source, layout, options.fray, mesh);
			auto copy = buildCopy(*source, layout, mesh);
			if (!copy) {
				logger::warn("cannot separate {}: its copy could not be created", shape.name.c_str());
				return false;
			}
			if (repeat) {
				retire(std::move(record->current));
				record->current = copy;
			} else {
				applied.push_back({ RE::NiPointer(&shape), RE::NiPointer(skin), source, copy });
			}
			skin->skinPartition = std::move(copy);
			logger::debug("separated {} in {:.2f} ms: {} vertices ({} from fraying), {} triangles", shape.name.c_str(),
				std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - started).count(), skin->skinPartition->vertexCount, mesh.frayOrigins.size(), mesh.indices.size() / 3);
			return true;
		}
	}

	bool separateShapes(RE::NiNode* root, const ClothBones& cloth, const Options& options, std::vector<AppliedShape>& applied)
	{
		std::vector<RE::BSTriShape*> shapes;
		collectShapes(root, shapes);
		bool succeeded = true;
		for (auto* shape : shapes) {
			succeeded &= separateShape(*shape, cloth, options, applied);
		}
		return succeeded;
	}

	void restoreShapes(std::vector<AppliedShape>& applied)
	{
		for (auto& record : applied) {
			if (record.skinInstance->skinPartition == record.current) {
				record.skinInstance->skinPartition = record.original;
			}
			retire(std::move(record.current));
		}
		applied.clear();
	}

	void releaseRetiredMeshes()
	{
		std::erase_if(retiredMeshes(), [](RetiredMesh& mesh) { return --mesh.framesRemaining <= 0; });
	}
}
