#include "PluginGrip.h"

#include "PluginGripPull.h"
#include "PluginSizedStruct.h"
#include "PluginVector.h"
#include "hdtSkyrimBone.h"
#include "hdtSkyrimPhysicsWorld.h"
#include "hdtSkyrimSystem.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <unordered_map>

namespace hdt
{
	namespace
	{
		constexpr float kDefaultStiffness = 60000.0f;
		constexpr float kDefaultMaxPull = 100000.0f;
		constexpr float kSlipDistance = 30.0f;
		constexpr std::uint32_t kReleaseAfterSteps = 3;
		constexpr std::uint32_t kMinStateSize = offsetof(StrandHoldState, tension);  // the handle must fit
		constexpr std::uint32_t kSlotBits = 8;
		constexpr std::uint32_t kSlotMask = (1u << kSlotBits) - 1;
		constexpr std::uint32_t kSerialMask = ~0u >> kSlotBits;

		float restOffset(const RE::NiNode& node)
		{
			return node.local.translate.Length() * (node.parent ? node.parent->world.scale : 1.0f);
		}

		SkyrimSystem* findSystem(const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems, std::uint64_t id)
		{
			for (auto& system : systems) {
				auto* skyrim = dynamic_cast<SkyrimSystem*>(system.get());
				if (skyrim && skyrim->m_gripKind && skyrim->m_gripId == id) {
					return skyrim;
				}
			}
			return nullptr;
		}

		void buildChains(SkyrimSystem& system)
		{
			auto& bones = system.getBones();
			if (system.m_gripBones.size() == bones.size()) {
				return;
			}
			std::unordered_map<const RE::NiNode*, int> byNode;
			byNode.reserve(bones.size());
			for (std::size_t i = 0; i < bones.size(); ++i) {
				byNode.emplace(static_cast<SkyrimBone*>(bones[i].get())->m_node.get(), static_cast<int>(i));
			}
			system.m_gripBones.assign(bones.size(), {});
			for (std::size_t i = 0; i < bones.size(); ++i) {
				auto& chain = system.m_gripBones[i];
				const RE::NiNode* node = static_cast<SkyrimBone*>(bones[i].get())->m_node.get();
				const RE::NiNode* above = node ? node->parent : nullptr;
				while (above && !byNode.contains(above)) {
					above = above->parent;
				}
				const int parent = above ? byNode.at(above) : -1;
				chain.parent = parent < static_cast<int>(i) ? parent : -1;
			}
		}

		// Repeated for every query, because an actor's scale and which bones are pinned can change while a system lives.
		void measureChains(SkyrimSystem& system)
		{
			const auto& bones = system.getBones();
			for (std::size_t i = 0; i < bones.size(); ++i) {
				auto& chain = system.m_gripBones[i];
				chain.root = -1;
				chain.top = -1;
				chain.restLength = 0.0f;
				if (chain.parent < 0) {
					continue;
				}
				const bool parentPinned = bones[chain.parent]->m_rig.isStaticOrKinematicObject();
				chain.root = parentPinned ? chain.parent : system.m_gripBones[chain.parent].root;
				chain.top = parentPinned ? static_cast<int>(i) : system.m_gripBones[chain.parent].top;
				chain.restLength = system.m_gripBones[chain.parent].restLength;
				const RE::NiNode* top = static_cast<SkyrimBone*>(bones[chain.parent].get())->m_node.get();
				for (const RE::NiNode* node = static_cast<SkyrimBone*>(bones[i].get())->m_node.get(); node && node != top; node = node->parent) {
					chain.restLength += restOffset(*node);
				}
			}
		}
	}

	GripService& GripService::instance()
	{
		static GripService service;
		return service;
	}

	GripService::Hold* GripService::find(std::uint32_t handle)
	{
		const std::uint32_t slot = (handle & kSlotMask) - 1;
		if (handle == 0 || slot >= kSlots) {
			return nullptr;
		}
		auto& hold = m_holds[slot];
		return hold.used && hold.serial == (handle >> kSlotBits) ? &hold : nullptr;
	}

	std::uint32_t GripService::queryStrands(const Vec3& center, float radius, StrandSegment* out, std::uint32_t capacity)
	{
		if (!finite(center) || !(radius > 0.0f) || !std::isfinite(radius)) {
			return 0;
		}
		auto* world = SkyrimPhysicsWorld::get();
		auto lock = world->lockSimulation();
		struct Found
		{
			float distance;
			StrandSegment segment;
		};
		std::vector<Found> found;
		const btVector3 point = toBt(center);
		for (auto& entry : world->systems()) {
			auto* system = dynamic_cast<SkyrimSystem*>(entry.get());
			if (!system || !system->m_gripKind) {
				continue;
			}
			buildChains(*system);
			measureChains(*system);
			const auto* reference = system->m_skeleton ? system->m_skeleton->GetUserData() : nullptr;
			const std::uint32_t owner = reference ? reference->GetFormID() : 0;
			auto& bones = system->getBones();
			for (std::size_t i = 0; i < bones.size(); ++i) {
				const auto& chain = system->m_gripBones[i];
				auto& bone = bones[i];
				const bool chained = chain.parent >= 0 && chain.root >= 0;
				// Cloth rigs often hang every bone straight off the prop root, so a plugin bone outside a chain is listed too.
				if ((!chained && *system->m_gripKind != StrandKind::Plugin) || bone->m_rig.isStaticOrKinematicObject()) {
					continue;
				}
				const btVector3 end = bone->m_rig.getWorldTransform().getOrigin();
				const btVector3 start = chained ? bones[chain.parent]->m_rig.getWorldTransform().getOrigin() : end;
				const float distance = distanceToSegment(point, start, end);
				if (distance > radius) {
					continue;
				}
				Found f;
				f.distance = distance;
				f.segment.system = system->m_gripId;
				f.segment.generation = 1;
				f.segment.bone = static_cast<std::uint32_t>(i);
				f.segment.strand = static_cast<std::uint32_t>(chained ? chain.top : i);
				f.segment.kind = *system->m_gripKind;
				f.segment.start = fromBt(start);
				f.segment.end = fromBt(end);
				f.segment.root = fromBt(end);
				if (chained) {
					const float rootRest = system->m_gripBones[chain.root].restLength;
					f.segment.restLengthStart = std::max(0.0f, system->m_gripBones[chain.parent].restLength - rootRest);
					f.segment.restLengthEnd = std::max(0.0f, chain.restLength - rootRest);
					f.segment.root = fromBt(bones[chain.root]->m_rig.getWorldTransform().getOrigin());
				}
				f.segment.owner = owner;
				found.push_back(f);
			}
		}
		std::sort(found.begin(), found.end(), [](const Found& a, const Found& b) { return a.distance < b.distance; });
		if (out && capacity > 0 && out->size >= sizeof(out->size)) {
			const std::uint32_t stride = out->size;
			auto* cursor = reinterpret_cast<std::byte*>(out);
			for (std::uint32_t i = 0; i < capacity && i < found.size(); ++i, cursor += stride) {
				auto& target = *reinterpret_cast<StrandSegment*>(cursor);
				target.size = stride;
				writeSized(found[i].segment, target);
			}
		}
		return static_cast<std::uint32_t>(found.size());
	}

	bool GripService::beginHold(const StrandHold& request, StrandHoldState& state)
	{
		writeSized(StrandHoldState{}, state);
		StrandHold hold;
		if (state.size < kMinStateSize || !readSized(request, hold)) {
			return false;
		}
		if (hold.hand >= kHandsMax || !finite(hold.local) || !finite(hold.target) || !std::isfinite(hold.stiffness) ||
			!std::isfinite(hold.maxPull) || hold.stiffness < 0.0f || hold.maxPull < 0.0f) {
			return false;
		}
		auto* world = SkyrimPhysicsWorld::get();
		auto lock = world->lockSimulation();
		auto* system = findSystem(world->systems(), hold.system);
		if (!system || hold.bone >= system->getBones().size() || system->getBones()[hold.bone]->m_rig.isStaticOrKinematicObject()) {
			return false;
		}
		Hold* slot = nullptr;
		std::uint32_t used = 0;
		for (auto& existing : m_holds) {
			if (!existing.used || existing.request.hand != hold.hand) {
				continue;
			}
			++used;
			if (existing.request.system == hold.system && existing.request.bone == hold.bone) {
				slot = &existing;
			}
		}
		if (!slot) {
			if (used >= kHoldsPerHand) {
				return false;
			}
			for (auto& candidate : m_holds) {
				if (!candidate.used) {
					slot = &candidate;
					break;
				}
			}
			if (!slot) {
				return false;
			}
			slot->used = true;
			slot->serial = ++m_serial & kSerialMask;
			slot->target = toBt(hold.target);
		}
		slot->request = hold;
		slot->missedSteps = 0;
		slot->state = StrandHoldState{};
		slot->state.handle = (slot->serial << kSlotBits) | static_cast<std::uint32_t>(slot - m_holds.data() + 1);
		return writeSized(slot->state, state);
	}

	bool GripService::updateHold(std::uint32_t handle, const Vec3& target, StrandHoldState& state)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		Hold* hold = find(handle);
		if (!hold || !finite(target)) {
			writeSized(StrandHoldState{}, state);
			return false;
		}
		hold->request.target = target;
		hold->missedSteps = 0;
		return writeSized(hold->state, state);
	}

	void GripService::endHold(std::uint32_t handle)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		if (Hold* hold = find(handle)) {
			hold->used = false;
		}
	}

	bool GripService::getHoldState(std::uint32_t handle, StrandHoldState& state)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		const Hold* hold = find(handle);
		return writeSized(hold ? hold->state : StrandHoldState{}, state) && hold;
	}

	void GripService::endAllHolds()
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		clear();
	}

	void GripService::clear()
	{
		for (auto& hold : m_holds) {
			hold.used = false;
		}
	}

	void GripService::releaseSystem(std::uint64_t system)
	{
		for (auto& hold : m_holds) {
			hold.used = hold.used && hold.request.system != system;
		}
	}

	void GripService::beginFrame(float simulatedTime, const btVector3& offset, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems)
	{
		m_offset = offset;
		for (auto& hold : m_holds) {
			hold.body = nullptr;
			if (!hold.used) {
				continue;
			}
			auto* system = findSystem(systems, hold.request.system);
			if (!system || hold.request.bone >= system->getBones().size() || ++hold.missedSteps > kReleaseAfterSteps) {
				hold.used = false;
				continue;
			}
			auto& body = system->getBones()[hold.request.bone]->m_rig;
			if (body.isStaticOrKinematicObject() || body.getInvMass() <= 0.0f) {
				hold.used = false;
				continue;
			}
			hold.targetVelocity = gripTargetVelocity(toBt(hold.request.target), hold.target, simulatedTime);
			if (!finite(fromBt(hold.targetVelocity))) {
				hold.used = false;
				continue;
			}
			hold.body = &body;
		}
	}

	void GripService::pull(float timeStep)
	{
		for (auto& hold : m_holds) {
			if (!hold.body) {
				continue;
			}
			const float stiffness = hold.request.stiffness > 0.0f ? hold.request.stiffness : kDefaultStiffness;
			const float maxPull = hold.request.maxPull > 0.0f ? hold.request.maxPull : kDefaultMaxPull;
			const btVector3 held = hold.body->getWorldTransform() * toBt(hold.request.local);
			const GripPull pull = gripPull(hold.target - m_offset - held, hold.body->getLinearVelocity(), hold.targetVelocity, stiffness, maxPull, timeStep);
			const btVector3 velocity = hold.body->getLinearVelocity() + pull.velocityChange;
			hold.body->setLinearVelocity(velocity);
			hold.body->setInterpolationLinearVelocity(velocity);
			hold.target += hold.targetVelocity * timeStep;
			hold.state.pulled = pull.share;
			hold.limited = pull.limited;
		}
	}

	void GripService::endFrame()
	{
		for (auto& hold : m_holds) {
			if (!hold.body) {
				continue;
			}
			const btVector3 held = hold.body->getWorldTransform() * toBt(hold.request.local);
			hold.state.heldWorld = fromBt(held);
			hold.state.tension = (hold.target - held).length();
			hold.state.slipped = hold.limited || hold.state.tension > kSlipDistance;
			hold.body = nullptr;
		}
	}
}
