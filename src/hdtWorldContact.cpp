#include "hdtWorldContact.h"

#include "hdtConvertNi.h"
#include "hdtSkinnedMesh/hdtHang.h"
#include "hdtSkinnedMesh/hdtStiffSpringConstraint.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hdt
{
	namespace
	{
		constexpr int kMaxPicksPerFrame = 96;
		constexpr int kSegmentPicks = 16;
		constexpr int kIdlePicks = 16;
		constexpr int kDistantPicks = 8;
		constexpr float kPicksFrameTime = 1.0f / 60.0f;
		constexpr float kMaxPicksScale = 4.0f;
		constexpr float kMaxSystemDistance = 2000.0f;
		constexpr float kPlaneMaxAge = 0.35f;
		constexpr float kReprobeBase = 0.20f;
		constexpr float kReprobeSpread = 0.10f;
		constexpr float kFixedPlaneMaxAge = 30.0f;
		constexpr float kFixedReprobeBase = 1.0f;
		constexpr float kFixedReprobeSpread = 0.5f;
		constexpr float kFixedPlaneLateralReach = 48.0f;
		constexpr float kProximityReach = 8.0f;
		constexpr float kProximityBase = 2.0f;
		constexpr int kProximityRays = 6;
		constexpr float kSamePlaneDot = 0.98f;
		constexpr float kSamePlaneOffset = 1.5f;
		constexpr float kSharePlaneReach = 40.0f;
		constexpr float kSegmentMovingInterval = 0.4f;
		constexpr float kSegmentIdleInterval = 3.0f;
		constexpr float kSegmentJitter = 0.3f;
		constexpr float kSegmentMinMotion = 0.5f;
		constexpr float kSegmentMaxLength = 200.0f;
		constexpr float kMinMotion = 0.14f;
		constexpr float kRecoverMinDistance = 6.0f;
		constexpr float kMaxMotion = 200.0f;
		constexpr float kFloorLift = 30.0f;
		constexpr float kFloorDrop = 300.0f;
		constexpr float kFloorMinNormalZ = 0.5f;
		constexpr float kProbeEpsilon = 0.0001f;
		constexpr std::size_t kMaxCachedVisibility = 64;
		constexpr float kPlaneReach = 300.0f;
		constexpr float kRestSlack = 4.0f;
		constexpr float kRecessReach = 24.0f;
		constexpr float kBackstopReach = 32.0f;
		constexpr int kBackstopQuickTries = 3;
		constexpr float kBackstopQuickRetry = 2.0f;
		constexpr float kBackstopSlowRetry = 10.0f;
		constexpr float kPinMoved = 1.0f;
		constexpr int kFloorPicks = 4;
		constexpr float kPastSurface = 0.5f;

		bool isSolidLayer(RE::COL_LAYER layer)
		{
			using L = RE::COL_LAYER;
			switch (layer) {
			case L::kStatic:
			case L::kAnimStatic:
			case L::kTransparent:
			case L::kClutter:
			case L::kWeapon:
			case L::kTrees:
			case L::kProps:
			case L::kTerrain:
			case L::kTrap:
			case L::kGround:
			case L::kDebrisSmall:
			case L::kDebrisLarge:
			case L::kTransparentSmall:
			case L::kTransparentSmallAnim:
				return true;
			default:
				return false;
			}
		}

		bool isSolidRoot(const RE::hkpCollidable& root)
		{
			const auto& filter = root.broadPhaseHandle.collisionFilterInfo;
			return root.broadPhaseHandle.type == static_cast<int>(RE::hkpWorldObject::BroadPhaseType::kEntity) &&
			       !(filter.filter & RE::CFilter::Flags::kNoCollision) &&
			       isSolidLayer(static_cast<RE::COL_LAYER>(filter.filter & RE::CFilter::Flags::kLayerMask));
		}

		using VisibilityCache = std::vector<std::pair<const RE::hkpCollidable*, bool>>;

		bool isVisibleSolid(const RE::hkpCollidable& root, VisibilityCache& cache)
		{
			for (const auto& entry : cache) {
				if (entry.first == &root) {
					return entry.second;
				}
			}
			bool visible = true;
			auto* ref = RE::TESHavokUtilities::FindCollidableRef(root);
			for (auto* node = ref ? ref->Get3D() : nullptr; node; node = node->parent) {
				if (node->GetAppCulled()) {
					visible = false;
					break;
				}
			}
			if (cache.size() < kMaxCachedVisibility) {
				cache.emplace_back(&root, visible);
			}
			return visible;
		}

		struct Hit
		{
			btVector3 point;
			btVector3 normal;
			bool fixed = false;
			bool leaving = false;
		};

		bool isFixedBody(const RE::hkpCollidable& root)
		{
			const auto* entity = root.GetOwner<RE::hkpEntity>();
			return entity && entity->motion.type.get() == RE::hkpMotion::MotionType::kFixed;
		}

		btVector3 toBtDirection(const RE::hkVector4& vector)
		{
			alignas(16) float values[4];
			_mm_store_ps(values, vector.quad);
			return btVector3(values[0], values[1], values[2]);
		}

		struct TriangleShape : RE::hkpConvexShape
		{
			std::uint64_t welding;
			RE::hkVector4 vertices[3];
		};
		static_assert(offsetof(TriangleShape, vertices) == 0x30);

		// A mesh wrapper takes a key of its own, but its GetContainer() skips to the mesh inside, so it is stepped through by hand.
		const RE::hkpShape* childShape(const RE::hkpShape& shape, RE::hkpShapeKey key, RE::hkpShapeBuffer& buffer)
		{
			using Type = RE::hkpShapeType;
			switch (shape.type) {
			case Type::kMOPP:
				return static_cast<const RE::hkpMoppBvTreeShape&>(shape).child.childShape;
			case Type::kList:
			case Type::kCollection:
			case Type::kTriangleCollection:
			case Type::kExtendedMesh:
			case Type::kCompressedMesh:
				{
					const auto* container = shape.GetContainer();
					return container ? container->GetChildShape(key, buffer) : nullptr;
				}
			default:
				return nullptr;
			}
		}

		// Havok turns the normal of a triangle toward the ray, so only the vertex order tells which side is the outside.
		bool hitFromBehind(const RE::hkpWorldRayCastOutput& hit, const btVector3& normal)
		{
			RE::hkpShapeBuffer buffer;
			const RE::hkpShape* shape = hit.rootCollidable->GetShape();
			for (const auto key : hit.shapeKeys) {
				if (!shape || key == RE::HK_INVALID_SHAPE_KEY) {
					break;
				}
				shape = childShape(*shape, key, buffer);
			}
			const auto* entity = hit.rootCollidable->GetOwner<RE::hkpEntity>();
			if (!shape || !entity || shape->type != RE::hkpShapeType::kTriangle) {
				return false;
			}
			const auto& vertices = static_cast<const TriangleShape*>(shape)->vertices;
			const btVector3 corner = toBtDirection(vertices[0]);
			const btVector3 local = (toBtDirection(vertices[1]) - corner).cross(toBtDirection(vertices[2]) - corner);
			const auto& rotation = entity->motion.motionState.transform.rotation;
			const btVector3 outward = toBtDirection(rotation.col0) * local.x() + toBtDirection(rotation.col1) * local.y() + toBtDirection(rotation.col2) * local.z();
			return outward.dot(normal) < -kSamePlaneDot * outward.length();
		}

		RE::bhkWorld* playerWorld()
		{
			const auto* player = RE::PlayerCharacter::GetSingleton();
			const auto* cell = player ? player->GetParentCell() : nullptr;
			return cell ? cell->GetbhkWorld() : nullptr;
		}

		bool castSolid(RE::bhkWorld& world, const btVector3& from, const btVector3& to, VisibilityCache& visibility, int& picks, Hit& out)
		{
			if (picks <= 0) {
				return false;
			}
			const float havokScale = RE::bhkWorld::GetWorldScale();
			const btVector3 delta = to - from;
			const float length = delta.length();
			if (length < kProbeEpsilon) {
				return false;
			}
			// Static because nothing frees the hit buffer Havok allocates for a collector that CommonLib made.
			static RE::hkpAllRayHitCollector collector;
			collector.hits._size = 0;
			RE::bhkPickData pick{};
			pick.allRayHitCollector = &collector;
			pick.rayOutput.Reset();
			pick.rayInput.from = RE::hkVector4(convertBt(from * havokScale));
			pick.rayInput.to = RE::hkVector4(convertBt(to * havokScale));
			pick.ray = pick.rayInput.to - pick.rayInput.from;
			pick.rayInput.enableShapeCollectionFilter = true;
			pick.rayInput.filterInfo.SetCollisionLayer(RE::COL_LAYER::kClutter);
			--picks;
			world.PickObject(pick);

			const RE::hkpWorldRayCastOutput* nearest = nullptr;
			for (const auto& entry : collector.hits) {
				if (entry.HasHit() && (!nearest || entry.hitFraction < nearest->hitFraction) && isSolidRoot(*entry.rootCollidable) &&
					isVisibleSolid(*entry.rootCollidable, visibility)) {
					nearest = &entry;
				}
			}
			if (!nearest) {
				return false;
			}
			btVector3 normal = toBtDirection(nearest->normal);
			if (normal.length2() < 0.5f) {
				return false;
			}
			normal.normalize();
			const bool alongRay = normal.dot(delta) > 0.0f;
			const bool behind = !alongRay && hitFromBehind(*nearest, normal);
			out.leaving = alongRay || behind;
			out.point = from + delta * nearest->hitFraction;
			out.normal = behind ? -normal : normal;
			out.fixed = isFixedBody(*nearest->rootCollidable);
			return true;
		}

		bool coversRecess(const SkinnedMeshBone* bone, const btVector3& point, const btVector3& normal)
		{
			if (bone->m_contact->recessDepth <= 0.0f) {
				return false;
			}
			for (const auto& plane : bone->m_contact->backstops) {
				if (plane.valid && std::abs(plane.normal.dot(normal)) > kSamePlaneDot &&
					std::abs(plane.normal.dot(point - plane.point) - bone->m_contact->recessDepth) < kSamePlaneOffset) {
					return true;
				}
			}
			return false;
		}

		bool restBehind(const SkinnedMeshBone* bone, const btVector3& point, const btVector3& normal)
		{
			return bone->m_contact->restKnown &&
			       (normal.dot(bone->m_contact->rest - point) < -kRestSlack || coversRecess(bone, point, normal));
		}

		bool restBehind(const SkinnedMeshSystem::ContactSegment& segment, const btVector3& point, const btVector3& normal)
		{
			const auto* a = segment.boneA;
			const auto* b = segment.boneB;
			const btVector3 rest = (a->m_contact->rest + b->m_contact->rest) * 0.5f;
			return (a->m_contact->restKnown && b->m_contact->restKnown && normal.dot(rest - point) < -kRestSlack) ||
			       coversRecess(a, point, normal) || coversRecess(b, point, normal);
		}

		bool samePlane(const SkinnedMeshBone::WorldPlane& plane, const btVector3& point, const btVector3& normal)
		{
			return plane.valid && plane.normal.dot(normal) > kSamePlaneDot && std::abs(normal.dot(point - plane.point)) < kSamePlaneOffset;
		}

		void setPlane(SkinnedMeshBone::WorldPlane& plane, const btVector3& point, const btVector3& normal, bool fixed)
		{
			plane.point = point;
			plane.normal = normal;
			plane.fixed = fixed;
			plane.age = 0.0f;
			plane.valid = true;
		}

		void adoptPlane(SkinnedMeshBone& bone, const btVector3& point, const btVector3& normal, bool fixed)
		{
			if (samePlane(bone.m_contact->plane, point, normal)) {
				setPlane(bone.m_contact->plane, point, normal, fixed);
				return;
			}
			for (auto& extra : bone.m_contact->extraPlanes) {
				if (samePlane(extra, point, normal)) {
					setPlane(extra, point, normal, fixed);
					return;
				}
			}
			if (bone.m_contact->plane.valid) {
				for (int i = SkinnedMeshBone::kExtraWorldPlanes - 1; i > 0; --i) {
					bone.m_contact->extraPlanes[i] = bone.m_contact->extraPlanes[i - 1];
				}
				bone.m_contact->extraPlanes[0] = bone.m_contact->plane;
			}
			setPlane(bone.m_contact->plane, point, normal, fixed);
		}

		void sharePlane(SkinnedMeshBone& bone, const btVector3& point, const btVector3& normal)
		{
			if (samePlane(bone.m_contact->plane, point, normal)) {
				return;
			}
			for (auto& extra : bone.m_contact->extraPlanes) {
				if (samePlane(extra, point, normal)) {
					extra.age = 0.0f;
					return;
				}
			}
			for (int i = SkinnedMeshBone::kExtraWorldPlanes - 1; i > 0; --i) {
				bone.m_contact->extraPlanes[i] = bone.m_contact->extraPlanes[i - 1];
			}
			setPlane(bone.m_contact->extraPlanes[0], point, normal, true);
		}

		void adoptHit(const std::vector<SkinnedMeshBone*>& bones, SkinnedMeshBone& finder, const Hit& hit)
		{
			adoptPlane(finder, hit.point, hit.normal, hit.fixed);
			if (!hit.fixed) {
				return;
			}
			for (auto* other : bones) {
				if (other == &finder || !other->m_worldContactEnabled || other->m_rig.isStaticOrKinematicObject() || !other->m_contact->restKnown) {
					continue;
				}
				if ((other->m_rig.getWorldTransform().getOrigin() - hit.point).length2() > kSharePlaneReach * kSharePlaneReach || restBehind(other, hit.point, hit.normal)) {
					continue;
				}
				sharePlane(*other, hit.point, hit.normal);
			}
		}

		bool planeStale(const SkinnedMeshBone* bone, const SkinnedMeshBone::WorldPlane& plane, const btVector3& position)
		{
			const btVector3 offset = position - plane.point;
			const float along = offset.dot(plane.normal);
			return plane.age > (plane.fixed ? kFixedPlaneMaxAge : kPlaneMaxAge) || restBehind(bone, plane.point, plane.normal) ||
			       offset.length2() > kPlaneReach * kPlaneReach ||
			       (plane.fixed && (offset - plane.normal * along).length2() > kFixedPlaneLateralReach * kFixedPlaneLateralReach);
		}

		float spread01(const void* object)
		{
			return static_cast<float>(std::hash<const void*>{}(object) % 101) / 100.0f;
		}

		float reprobeDelay(const SkinnedMeshBone* bone)
		{
			const float jitter = spread01(bone);
			return bone->m_contact->plane.fixed ? kFixedReprobeBase + kFixedReprobeSpread * jitter : kReprobeBase + kReprobeSpread * jitter;
		}

		bool recoverFromRest(RE::bhkWorld& world, const SkinnedMeshBone* bone, const btVector3& position, VisibilityCache& visibility, int& picks, Hit& out)
		{
			if (picks <= 0 || !bone->m_contact->restKnown ||
				(position - bone->m_contact->rest).length2() < kRecoverMinDistance * kRecoverMinDistance) {
				return false;
			}
			return castSolid(world, bone->m_contact->rest, position, visibility, picks, out) && !out.leaving &&
			       out.normal.dot(position - out.point) < 0.0f;
		}

		bool probeNeighbourhood(RE::bhkWorld& world, const SkinnedMeshBone* bone, const btVector3& position, VisibilityCache& visibility, int& picks, Hit& best)
		{
			static const btVector3 axes[kProximityRays] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } };
			float bestDistance = kProximityReach + 1.0f;
			bool any = false;
			for (const auto& axis : axes) {
				Hit hit;
				if (!castSolid(world, position, position + axis * kProximityReach, visibility, picks, hit) || restBehind(bone, hit.point, hit.normal)) {
					continue;
				}
				const float distance = (hit.point - position).length();
				if (distance < bestDistance) {
					bestDistance = distance;
					best = hit;
					any = true;
				}
			}
			return any;
		}

		void findBackstops(RE::bhkWorld& world, SkinnedMeshBone& bone, VisibilityCache& visibility, int& picks)
		{
			static const btVector3 axes[SkinnedMeshBone::kWorldBackstops] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 } };
			const btVector3& rest = bone.m_contact->rest;
			float nearestExit = kRecessReach;
			int exit = -1;
			for (int i = 0; i < SkinnedMeshBone::kWorldBackstops; ++i) {
				Hit hit;
				if (!castSolid(world, rest, rest + axes[i] * kBackstopReach, visibility, picks, hit) || !hit.fixed) {
					continue;
				}
				if (!hit.leaving) {
					setPlane(bone.m_contact->backstops[i], hit.point, hit.normal, true);
					continue;
				}
				const float depth = hit.normal.dot(hit.point - rest);
				if (depth > 0.0f && depth < nearestExit) {
					if (exit >= 0) {
						bone.m_contact->backstops[exit].valid = false;
					}
					nearestExit = depth;
					exit = i;
					bone.m_contact->recessDepth = depth;
					setPlane(bone.m_contact->backstops[i], rest, hit.normal, true);
				}
			}
			if (exit >= 0) {
				bone.m_contact->clearPlanes();
			}
		}

		// Returns false when the bone must wait for picks before it may look for other surfaces.
		bool updateBackstops(RE::bhkWorld& world, SkinnedMeshBone& bone, float timeStep, VisibilityCache& visibility, int& picks)
		{
			const auto& planes = bone.m_contact->backstops;
			if (!bone.m_contact->pin || std::any_of(std::begin(planes), std::end(planes), [](const auto& plane) { return plane.valid; })) {
				return true;
			}
			bone.m_contact->backstopWait -= timeStep;
			if (bone.m_contact->backstopWait > 0.0f) {
				return true;
			}
			if (picks < SkinnedMeshBone::kWorldBackstops) {
				return bone.m_contact->backstopTries > 0;
			}
			bone.m_contact->backstopTries = std::min(bone.m_contact->backstopTries + 1, kBackstopQuickTries);
			bone.m_contact->backstopWait = bone.m_contact->backstopTries < kBackstopQuickTries ? kBackstopQuickRetry : kBackstopSlowRetry;
			findBackstops(world, bone, visibility, picks);
			return true;
		}

		btVector3 nodeOrigin(const SkinnedMeshBone& bone)
		{
			return (bone.m_rig.getWorldTransform() * bone.m_rigToLocal).getOrigin();
		}

		// The pose a mesh starts in can be far from how it hangs, so a pinned bone rests straight below its pin.
		void learnRests(SkinnedMeshSystem& system)
		{
			constexpr float kScaleChanged = 0.01f;
			const auto& contacts = system.worldContactBones();
			for (auto* bone : contacts) {
				// The springs scale with their bones, and the length the bone hangs at with them.
				const float scale = bone->m_currentTransform.getScale();
				if (bone->m_contact->hangLearned && std::abs(scale - bone->m_contact->hangScale) > kScaleChanged * bone->m_contact->hangScale) {
					bone->m_contact->forgetRest();
				}
				if (!bone->m_contact->pin) {
					continue;
				}
				const btVector3 origin = nodeOrigin(*bone->m_contact->pin);
				bone->m_contact->rest += origin - bone->m_contact->pinOrigin;
				bone->m_contact->pinOrigin = origin;
				if ((origin - bone->m_contact->backstopAnchor).length2() > kPinMoved * kPinMoved) {
					bone->m_contact->forgetBackstops();
					bone->m_contact->backstopAnchor = origin;
					bone->m_contact->backstopWait = kBackstopQuickRetry;
				}
			}
			if (std::all_of(contacts.begin(), contacts.end(), [](const auto* bone) { return bone->m_contact->hangLearned; })) {
				return;
			}
			const auto& bones = system.getBones();
			std::unordered_map<const SkinnedMeshBone*, int> indices;
			std::vector<bool> pinned;
			for (const auto& bone : bones) {
				indices.emplace(bone.get(), static_cast<int>(pinned.size()));
				pinned.push_back(bone->m_rig.isStaticOrKinematicObject());
			}
			std::vector<HangSpring> springs;
			for (const auto* spring : system.springs()) {
				const auto a = indices.find(spring->m_boneA);
				const auto b = indices.find(spring->m_boneB);
				if (a != indices.end() && b != indices.end()) {
					springs.push_back({ a->second, b->second, spring->m_maxDistance });
				}
			}
			const auto hangs = findHangs(pinned, springs);
			for (auto* bone : contacts) {
				if (bone->m_contact->hangLearned) {
					continue;
				}
				const auto found = indices.find(bone);
				const Hang hang = found != indices.end() ? hangs[found->second] : Hang{};
				bone->m_contact->rest = bone->m_rig.getWorldTransform().getOrigin();
				if (hang.pin >= 0) {
					bone->m_contact->pin = bones[hang.pin].get();
					bone->m_contact->pinOrigin = nodeOrigin(*bone->m_contact->pin);
					bone->m_contact->backstopAnchor = bone->m_contact->pinOrigin;
					bone->m_contact->hung = true;
					bone->m_contact->rest += bone->m_contact->pinOrigin - btVector3(0, 0, hang.length) - nodeOrigin(*bone);
				}
				bone->m_contact->restKnown = hang.pin >= 0 || !bone->m_contact->hung;
				bone->m_contact->hangLearned = true;
				bone->m_contact->hangScale = bone->m_currentTransform.getScale();
			}
		}

		// Returns false when the bone must wait for picks.
		bool probeBone(RE::bhkWorld& world, const std::vector<SkinnedMeshBone*>& bones, SkinnedMeshBone& bone, float timeStep, VisibilityCache& visibility, int& picks)
		{
			auto& plane = bone.m_contact->plane;
			const btVector3 position = bone.m_rig.getWorldTransform().getOrigin();
			if (!updateBackstops(world, bone, timeStep, visibility, picks)) {
				return false;
			}

			const btVector3 motion = position - bone.m_contact->previous;
			const float margin = bone.m_worldContactMargin;
			btVector3 from, to;
			if (plane.valid) {
				if (plane.age < reprobeDelay(&bone)) {
					if (bone.m_worldContact != SkinnedMeshBone::WorldContact::Surface || motion.length2() < kMinMotion * kMinMotion) {
						return true;
					}
					if (picks <= 0) {
						return false;
					}
					Hit other;
					const bool jumped = motion.length2() > kMaxMotion * kMaxMotion;
					if ((!jumped && castSolid(world, bone.m_contact->previous, position + motion.normalized() * margin, visibility, picks, other) &&
							!restBehind(&bone, other.point, other.normal)) ||
						recoverFromRest(world, &bone, position, visibility, picks, other)) {
						adoptHit(bones, bone, other);
					}
					bone.m_contact->previous = position;
					return true;
				}
				from = plane.point + plane.normal * (margin + 1.0f);
				to = plane.point - plane.normal * (margin + 1.0f);
			} else if (bone.m_worldContact == SkinnedMeshBone::WorldContact::Floor) {
				from = position + btVector3(0, 0, kFloorLift);
				to = position - btVector3(0, 0, kFloorDrop);
			} else {
				const float distance2 = motion.length2();
				if (distance2 > kMaxMotion * kMaxMotion) {
					if (picks <= 0) {
						return false;
					}
					Hit recovered;
					if (recoverFromRest(world, &bone, position, visibility, picks, recovered)) {
						adoptHit(bones, bone, recovered);
					}
					bone.m_contact->previous = position;
					return true;
				}
				if (distance2 < kMinMotion * kMinMotion) {
					if (plane.age < kProximityBase + reprobeDelay(&bone)) {
						return true;
					}
					if (picks < kProximityRays) {
						return false;
					}
					Hit neighbour;
					plane.age = 0.0f;
					if (recoverFromRest(world, &bone, position, visibility, picks, neighbour) ||
						probeNeighbourhood(world, &bone, position, visibility, picks, neighbour)) {
						adoptHit(bones, bone, neighbour);
					}
					return true;
				}
				from = bone.m_contact->previous;
				to = position + motion.normalized() * margin;
			}

			if (picks <= 0) {
				return false;
			}
			bone.m_contact->previous = position;
			Hit hit;
			const bool found = castSolid(world, from, to, visibility, picks, hit) &&
			                   !restBehind(&bone, hit.point, hit.normal) &&
			                   (bone.m_worldContact != SkinnedMeshBone::WorldContact::Floor || hit.normal.z() >= kFloorMinNormalZ);
			if (found) {
				adoptHit(bones, bone, hit);
			} else {
				plane.valid = false;
				Hit recovered;
				if (bone.m_worldContact == SkinnedMeshBone::WorldContact::Surface &&
					recoverFromRest(world, &bone, position, visibility, picks, recovered)) {
					adoptHit(bones, bone, recovered);
				}
			}
			return true;
		}

		void probeBones(RE::bhkWorld& world, const std::vector<SkinnedMeshBone*>& bones, const btVector3& playerPosition, float timeStep, VisibilityCache& visibility, int& picks)
		{
			static std::vector<SkinnedMeshBone*> moving;
			static std::vector<SkinnedMeshBone*> idle;
			static std::vector<SkinnedMeshBone*> distant;
			moving.clear();
			idle.clear();
			distant.clear();
			for (auto* bone : bones) {
				auto& plane = bone->m_contact->plane;
				plane.age += timeStep;
				const btVector3 position = bone->m_rig.getWorldTransform().getOrigin();
				if (plane.valid && planeStale(bone, plane, position)) {
					plane.valid = false;
				}
				for (auto& extra : bone->m_contact->extraPlanes) {
					extra.age += timeStep;
					if (extra.valid && planeStale(bone, extra, position)) {
						extra.valid = false;
					}
				}
				if ((position - playerPosition).length2() > kMaxSystemDistance * kMaxSystemDistance) {
					bone->m_contact->clearPlanes();
					bone->m_contact->seen = false;
					if (bone->m_worldContactEnabled && !bone->m_rig.isStaticOrKinematicObject()) {
						distant.push_back(bone);
					}
					continue;
				}
				if (!bone->m_contact->seen) {
					bone->m_contact->previous = position;
					bone->m_contact->seen = true;
					continue;
				}
				if (!bone->m_worldContactEnabled) {
					bone->m_contact->clearPlanes();
					bone->m_contact->previous = position;
					continue;
				}
				if (bone->m_rig.isStaticOrKinematicObject()) {
					bone->m_contact->previous = position;
					continue;
				}
				const bool moved = (position - bone->m_contact->previous).length2() >= kMinMotion * kMinMotion;
				(moved ? moving : idle).push_back(bone);
			}

			const auto probe = [&](const std::vector<SkinnedMeshBone*>& group, std::size_t& cursor, int& budget) {
				const std::size_t first = group.empty() ? 0 : cursor % group.size();
				std::size_t next = first + 1;
				bool starved = false;
				for (std::size_t i = 0; i < group.size(); ++i) {
					if (!probeBone(world, bones, *group[(first + i) % group.size()], timeStep, visibility, budget) && !starved) {
						starved = true;
						next = first + i;
					}
				}
				cursor = next;
			};
			// Moving bones go first: one that waits for a pick can already be inside a wall.
			static std::size_t movingCursor = 0;
			static std::size_t idleCursor = 0;
			static std::size_t distantCursor = 0;
			picks -= kIdlePicks + kDistantPicks;
			probe(moving, movingCursor, picks);
			picks += kIdlePicks;
			probe(idle, idleCursor, picks);
			picks += kDistantPicks;
			// Far cloth is still seen blowing through a wall, so it keeps the walls that need no further picks.
			const std::size_t distantFirst = distant.empty() ? 0 : distantCursor % distant.size();
			std::size_t distantServed = 0;
			for (std::size_t i = 0; i < distant.size(); ++i) {
				if (picks >= SkinnedMeshBone::kWorldBackstops) {
					distantServed = i + 1;
				}
				updateBackstops(world, *distant[(distantFirst + i) % distant.size()], timeStep, visibility, picks);
			}
			distantCursor = distantFirst + distantServed;
		}

		void probeSegments(RE::bhkWorld& world, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems, const btVector3& playerPosition, float timeStep, VisibilityCache& visibility, int& picks)
		{
			static std::size_t segmentCursor = 0;
			static std::vector<SkinnedMeshSystem::ContactSegment*> segments;
			segments.clear();
			for (auto& system : systems) {
				for (auto& segment : system->worldContactSegments()) {
					segments.push_back(&segment);
				}
			}
			const std::size_t segmentCount = segments.size();
			std::size_t segmentNext = segmentCount ? segmentCursor % segmentCount : 0;
			bool segmentStarved = false;
			for (std::size_t i = 0; i < segmentCount; ++i) {
				auto& segment = *segments[(segmentCursor + i) % segmentCount];
				auto& plane = segment.plane;
				segment.sinceCast += timeStep;
				plane.age += timeStep;
				const btVector3 a = segment.boneA->m_rig.getWorldTransform().getOrigin();
				const btVector3 b = segment.boneB->m_rig.getWorldTransform().getOrigin();
				if (plane.valid && (plane.age > (plane.fixed ? kFixedPlaneMaxAge : kPlaneMaxAge) || restBehind(segment, plane.point, plane.normal))) {
					plane.valid = false;
				}
				const bool bothFixed = segment.boneA->m_rig.isStaticOrKinematicObject() && segment.boneB->m_rig.isStaticOrKinematicObject();
				if (!segment.boneA->m_worldContactEnabled || !segment.boneB->m_worldContactEnabled || bothFixed ||
					((a + b) * 0.5f - playerPosition).length2() > kMaxSystemDistance * kMaxSystemDistance) {
					plane.valid = false;
					segment.seen = false;
					continue;
				}
				if (!segment.seen) {
					segment.previousA = a;
					segment.previousB = b;
					segment.seen = true;
					continue;
				}
				const btVector3 along = b - a;
				const float length = along.length();
				if (length < kProbeEpsilon || length > kSegmentMaxLength) {
					plane.valid = false;
					continue;
				}
				const bool moving = (a - segment.previousA).length() + (b - segment.previousB).length() > kSegmentMinMotion;
				const float jitter = kSegmentJitter * spread01(&segment);
				if (segment.sinceCast < (moving ? kSegmentMovingInterval : kSegmentIdleInterval) + jitter) {
					continue;
				}
				if (picks <= 0) {
					if (!segmentStarved) {
						segmentStarved = true;
						segmentNext = segmentCursor + i;
					}
					continue;
				}
				segment.sinceCast = 0.0f;
				segment.previousA = a;
				segment.previousB = b;
				Hit hit;
				if (castSolid(world, a, b, visibility, picks, hit) && !restBehind(segment, hit.point, hit.normal)) {
					setPlane(plane, hit.point, hit.normal, hit.fixed);
					segment.t = std::clamp(along.dot(hit.point - a) / (length * length), 0.0f, 1.0f);
				} else {
					plane.valid = false;
				}
			}
			segmentCursor = segmentNext;
		}
	}

	std::optional<float> WorldContactSampler::floorBelow(const btVector3& from, float reach)
	{
		auto* world = playerWorld();
		if (!world) {
			return std::nullopt;
		}
		VisibilityCache visibility;
		int picks = kFloorPicks;
		Hit hit;
		btVector3 start = from;
		const btVector3 end = from - btVector3(0, 0, reach);
		while (start.z() > end.z() && castSolid(*world, start, end, visibility, picks, hit)) {
			if (!hit.leaving) {
				return hit.point.z();
			}
			start = hit.point - btVector3(0, 0, kPastSurface);
		}
		return std::nullopt;
	}

	void WorldContactSampler::update(float timeStep, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems)
	{
		static VisibilityCache visibility;
		static std::vector<SkinnedMeshBone*> bones;
		visibility.clear();
		bones.clear();
		for (auto& system : systems) {
			for (auto* bone : system->worldContactBones()) {
				bones.push_back(bone);
			}
		}
		if (bones.empty()) {
			return;
		}

		const auto* player = RE::PlayerCharacter::GetSingleton();
		auto* world = playerWorld();
		if (!world) {
			reset(systems);
			return;
		}
		for (auto& system : systems) {
			learnRests(*system);
		}
		const btVector3 playerPosition = convertNi(player->GetPosition());
		// Slow frames get more picks, so that cloth is checked as often per second as in fast ones.
		const float scale = std::clamp(timeStep / kPicksFrameTime, 1.0f, kMaxPicksScale);
		int picks = static_cast<int>(kMaxPicksPerFrame * scale) - kSegmentPicks;
		probeBones(*world, bones, playerPosition, timeStep, visibility, picks);
		picks += kSegmentPicks;
		probeSegments(*world, systems, playerPosition, timeStep, visibility, picks);
	}

	void WorldContactSampler::reset(const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems)
	{
		for (auto& system : systems) {
			system->resetWorldContacts();
		}
	}
}
