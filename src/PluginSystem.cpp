#include "PluginSystem.h"

#include "PluginForceField.h"
#include "PluginInterfaceImpl.h"
#include "PluginSizedStruct.h"
#include "PluginVector.h"
#include "hdtConvertNi.h"
#include "hdtDefaultBBP.h"
#include "hdtSkyrimPhysicsWorld.h"

#include <algorithm>
#include <cmath>

namespace hdt
{
	namespace
	{
		constexpr float kMinMassScale = 0.01f;
		constexpr float kMaxMassScale = 100.0f;
		constexpr std::uint32_t kMaxSmoothing = 16;
		constexpr float kMinFraySize = 0.1f;
		constexpr float kMaxFraySize = 100.0f;
		constexpr std::uint32_t kMaxFrayTriangles = 16384;

		void zeroMotion(btRigidBody& body)
		{
			static const btVector3 zero(0, 0, 0);
			body.clearForces();
			body.setLinearVelocity(zero);
			body.setAngularVelocity(zero);
			body.setInterpolationLinearVelocity(zero);
			body.setInterpolationAngularVelocity(zero);
		}
	}

	PluginSystem::PluginSystem(RE::NiPointer<RE::NiNode> root, std::string physicsFile, std::uint64_t gripFlags) :
		m_root(std::move(root)), m_physicsFile(std::move(physicsFile)), m_gripFlags(gripFlags)
	{}

	bool PluginSystem::build()
	{
		DefaultBBP::PhysicsFile_t file;
		if (!m_physicsFile.empty()) {
			file.first = m_physicsFile;
		} else {
			file = DefaultBBP::instance()->scanBBP(m_root.get());
		}
		if (file.first.empty()) {
			return false;
		}
		m_physicsFile = file.first;

		m_system = SkyrimSystemCreator().createOrUpdateSystem(m_root.get(), m_root.get(), &file, {}, nullptr);
		if (!m_system) {
			return false;
		}

		m_springs = m_system->stiffSprings();
		// Spring lengths are measured at the root's current scale; without this the first step would scale them a second time.
		for (auto* spring : m_springs) {
			spring->m_scaleA = spring->m_boneA->m_currentTransform.getScale();
			spring->m_scaleB = spring->m_boneB->m_currentTransform.getScale();
		}
		m_system->m_capsuleCollisions = true;
		if (m_gripFlags & kGripBones) {
			m_system->m_gripKind = StrandKind::Plugin;
		}
		m_pinned.assign(m_system->getBones().size(), 0);
		m_pinnedBodies.assign(m_system->getBones().size(), {});
		m_massScale.assign(m_system->getBones().size(), 1.0f);
		setSimulated(true);
		return true;
	}

	void PluginSystem::teardown()
	{
		setSimulated(false);
		// A PostStepEvent listener may still be reading a system that was not simulated.
		SkyrimPhysicsWorld::get()->waitForStep();
		meshsep::restoreShapes(m_separated);
		m_separationDirty = false;
		m_separationState = MeshSeparationState::None;
		m_system = nullptr;
		m_springs.clear();
		m_pinned.clear();
		m_pinnedBodies.clear();
		m_massScale.clear();
	}

	void PluginSystem::destroy()
	{
		g_pluginInterface.forgetPluginSystem(this);
		teardown();
		delete this;
	}

	void PluginSystem::setSimulated(bool simulated)
	{
		if (!m_system || simulated == m_simulated) {
			return;
		}
		m_simulated = simulated;
		if (simulated) {
			auto* world = SkyrimPhysicsWorld::get();
			world->addSkinnedMeshSystem(m_system.get());
			// The world cannot update the constraints of a bone unpinned while the system was out of it.
			const auto lock = world->lockSimulation();
			for (auto& b : m_system->getBones()) {
				world->updateConstraintsForBone(b.get());
			}
		} else {
			SkyrimPhysicsWorld::get()->removeSkinnedMeshSystem(m_system.get());
		}
		g_pluginInterface.countSimulatedSystem(simulated ? 1 : -1);
	}

	SkyrimBone* PluginSystem::bone(std::uint32_t index) const
	{
		if (!m_system) {
			return nullptr;
		}
		const auto& bones = m_system->getBones();
		return index < bones.size() ? static_cast<SkyrimBone*>(bones[index].get()) : nullptr;
	}

	std::uint32_t PluginSystem::boneCount() const
	{
		return m_system ? static_cast<std::uint32_t>(m_system->getBones().size()) : 0;
	}

	const char* PluginSystem::boneName(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b ? b->m_name.c_str() : nullptr;
	}

	std::int32_t PluginSystem::findBone(const char* name) const
	{
		return m_system && name ? m_system->findBoneIdx(RE::BSFixedString(name)) : -1;
	}

	RE::NiNode* PluginSystem::boneNode(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b ? b->m_node.get() : nullptr;
	}

	void PluginSystem::getBoneTransform(std::uint32_t index, RE::NiTransform& out) const
	{
		if (auto* b = bone(index)) {
			// Between a step and the write, m_currentTransform is still relative to the origin the step ran around.
			btQsTransform current = b->m_currentTransform;
			const btTransform world = b->m_rig.getWorldTransform() * b->m_rigToLocal;
			current.setBasis(world.getBasis());
			current.setOrigin(world.getOrigin());
			out = convertBt(current);
		}
	}

	float PluginSystem::getBoneScale(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b ? b->m_currentTransform.getScale() : 0.0f;
	}

	void PluginSystem::refreshPinnedBone(SkyrimBone& target)
	{
		m_system->m_gripBones.clear();    // the grip chains start below pinned bones
		m_system->markHardLimitsDirty();  // and so does what world contact knows about where bones hang
		zeroMotion(target.m_rig);
		SkyrimPhysicsWorld::get()->updateConstraintsForBone(&target);
	}

	void PluginSystem::pinBone(std::uint32_t index)
	{
		auto* b = bone(index);
		if (!b) {
			return;
		}
		m_pinned[index] = 1;
		b->m_pinTarget.reset();
		if (b->m_rig.isStaticOrKinematicObject()) {
			return;
		}
		m_pinnedBodies[index].pin(b->m_rig, b->m_currentTransform.getScale());
		refreshPinnedBone(*b);
	}

	void PluginSystem::pinBoneToNode(std::uint32_t index, RE::NiAVObject* anchor)
	{
		pinBone(index);
		if (auto* b = bone(index)) {
			b->m_pinTarget.reset(anchor);
		}
	}

	void PluginSystem::unpinBone(std::uint32_t index)
	{
		auto* b = bone(index);
		if (!b || !m_pinned[index]) {
			return;
		}
		m_pinned[index] = 0;
		b->m_pinTarget.reset();
		if (m_pinnedBodies[index].unpin(b->m_rig, b->m_currentTransform.getScale())) {
			refreshPinnedBone(*b);
		}
	}

	bool PluginSystem::isBonePinned(std::uint32_t index) const
	{
		return bone(index) && m_pinned[index];
	}

	bool PluginSystem::isBoneKinematic(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b && b->m_rig.isStaticOrKinematicObject();
	}

	bool PluginSystem::getBodyState(std::uint32_t index, BodyState& out) const
	{
		auto* b = bone(index);
		if (!b) {
			return false;
		}
		const auto& transform = b->m_rig.getWorldTransform();
		const auto rotation = transform.getRotation();
		out.position = fromBt(transform.getOrigin());
		out.rotation = { rotation.x(), rotation.y(), rotation.z(), rotation.w() };
		out.linearVelocity = fromBt(b->m_rig.getLinearVelocity());
		out.angularVelocity = fromBt(b->m_rig.getAngularVelocity());
		return true;
	}

	void PluginSystem::setBodyState(std::uint32_t index, const BodyState& state)
	{
		auto* b = bone(index);
		const btQuaternion rotation(state.rotation.x, state.rotation.y, state.rotation.z, state.rotation.w);
		if (!b || !finite(state.position) || !finite(state.linearVelocity) || !finite(state.angularVelocity) ||
			!std::isfinite(rotation.length2()) || rotation.length2() < kMinVectorLength2) {
			return;
		}
		const btTransform transform(rotation.normalized(), toBt(state.position));
		b->m_rig.setWorldTransform(transform);
		b->m_rig.setInterpolationWorldTransform(transform);
		b->m_rig.updateInertiaTensor();
		b->m_rig.setLinearVelocity(toBt(state.linearVelocity));
		b->m_rig.setAngularVelocity(toBt(state.angularVelocity));
		b->m_rig.setInterpolationLinearVelocity(toBt(state.linearVelocity));
		b->m_rig.setInterpolationAngularVelocity(toBt(state.angularVelocity));
	}

	float PluginSystem::getInverseMass(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b ? freeInverseMass(b->m_rig) : 0.0f;
	}

	void PluginSystem::setMassScale(std::uint32_t index, float scale)
	{
		auto* b = bone(index);
		if (!b || !std::isfinite(scale) || scale <= 0.0f || b->m_rig.isStaticOrKinematicObject() || b->m_rig.getInvMass() <= 0.0f) {
			return;
		}
		const float clamped = std::clamp(scale, kMinMassScale, kMaxMassScale);
		const float ratio = clamped / m_massScale[index];
		const btVector3 invInertia = b->m_rig.getInvInertiaDiagLocal();
		const btVector3 inertia(
			invInertia.x() > 0.0f ? 1.0f / invInertia.x() : 0.0f,
			invInertia.y() > 0.0f ? 1.0f / invInertia.y() : 0.0f,
			invInertia.z() > 0.0f ? 1.0f / invInertia.z() : 0.0f);
		b->m_rig.setMassProps(ratio / b->m_rig.getInvMass(), inertia * ratio);
		b->m_rig.updateInertiaTensor();
		m_massScale[index] = clamped;
	}

	void PluginSystem::applyCentralImpulse(std::uint32_t index, const Vec3& impulse)
	{
		if (auto* b = bone(index); b && finite(impulse)) {
			b->m_rig.applyCentralImpulse(toBt(impulse));
		}
	}

	void PluginSystem::setWorldContactEnabled(std::uint32_t index, bool enabled)
	{
		if (auto* b = bone(index)) {
			b->m_worldContactEnabled = enabled;
			if (!enabled && b->m_contact) {
				b->m_contact->clearPlanes();
			}
		}
	}

	void PluginSystem::applyForceField(const ForceField& callerField)
	{
		ForceField field;
		if (!m_system || !readSized(callerField, field) || !isUsable(field)) {
			return;
		}
		struct Hit
		{
			btRigidBody* rig;
			ForceFieldPush push;
		};
		std::vector<Hit> hits;
		hits.reserve(m_system->getBones().size());
		float totalWeight = 0.0f;
		for (auto& b : m_system->getBones()) {
			btRigidBody& rig = b->m_rig;
			if (rig.isStaticOrKinematicObject() || rig.getInvMass() <= 0.0f) {
				continue;
			}
			if (const auto push = forceFieldPush(field, rig.getWorldTransform().getOrigin())) {
				hits.push_back({ &rig, *push });
				totalWeight += push->weight;
			}
		}
		if (totalWeight <= 0.0f) {
			return;
		}
		for (const auto& [rig, push] : hits) {
			const btVector3 velocity = rig->getLinearVelocity();
			const float speed = forceFieldSpeed(field, push.weight, totalWeight, rig->getInvMass(), velocity.dot(push.direction));
			rig->setLinearVelocity(velocity + push.direction * speed);
			rig->activate();
		}
	}

	void PluginSystem::applyCentralForce(std::uint32_t index, const Vec3& force)
	{
		if (auto* b = bone(index); b && finite(force)) {
			b->m_rig.applyCentralForce(toBt(force));
		}
	}

	void PluginSystem::setAngularFactor(std::uint32_t index, const Vec3& factor)
	{
		if (auto* b = bone(index); b && finite(factor)) {
			b->m_rig.setAngularFactor(toBt(factor));
		}
	}

	bool PluginSystem::getWindVelocity(std::uint32_t index, Vec3& out) const
	{
		auto* b = bone(index);
		if (!b) {
			return false;
		}
		out = fromBt(SkyrimPhysicsWorld::get()->windVelocity() * (b->m_windFactor * m_system->m_windFactor));
		return true;
	}

	void PluginSystem::setWindFactor(std::uint32_t index, float factor)
	{
		if (auto* b = bone(index); b && std::isfinite(factor)) {
			b->m_windFactor = std::max(factor, 0.0f);
		}
	}

	bool PluginSystem::getWindForce(std::uint32_t index, Vec3& out) const
	{
		auto* b = bone(index);
		if (!b) {
			return false;
		}
		out = m_simulated && !b->m_rig.isStaticOrKinematicObject() ? fromBt(b->m_windForce) : Vec3{};
		return true;
	}

	std::int32_t PluginSystem::indexOf(const SkinnedMeshBone* bone) const
	{
		const auto& bones = m_system->getBones();
		for (std::size_t i = 0; i < bones.size(); ++i) {
			if (bones[i].get() == bone) {
				return static_cast<std::int32_t>(i);
			}
		}
		return -1;
	}

	bool PluginSystem::getSpring(std::uint32_t index, SpringInfo& out) const
	{
		if (index >= m_springs.size()) {
			return false;
		}
		const auto* s = m_springs[index];
		const auto a = indexOf(s->m_boneA);
		const auto b = indexOf(s->m_boneB);
		if (a < 0 || b < 0) {
			return false;
		}
		out.boneA = static_cast<std::uint32_t>(a);
		out.boneB = static_cast<std::uint32_t>(b);
		out.minDistance = s->m_minDistance;
		out.maxDistance = s->m_maxDistance;
		return true;
	}

	void PluginSystem::setSpringOptions(std::uint32_t index, const SpringOptions& callerOptions)
	{
		SpringOptions options;
		if (index >= m_springs.size() || !readSized(callerOptions, options)) {
			return;
		}
		auto* s = m_springs[index];
		s->m_correctiveLimit = options.limitMode == SpringLimitMode::Corrective;
		const bool hardLimit = options.limitMode == SpringLimitMode::Hard;
		if (s->m_hardLimit != hardLimit) {
			s->m_hardLimit = hardLimit;
			m_system->markHardLimitsDirty();
		}
		s->overrideSolverIterations(options.solverIterations);
	}

	void PluginSystem::breakSpring(std::uint32_t index)
	{
		if (index >= m_springs.size() || m_springs[index]->m_broken) {
			return;
		}
		m_springs[index]->m_broken = true;
		m_system->markHardLimitsDirty();
		requestSeparation();
	}

	bool PluginSystem::isSpringBroken(std::uint32_t index) const
	{
		return index < m_springs.size() && m_springs[index]->m_broken;
	}

	void PluginSystem::setMeshSeparation(const MeshSeparationOptions& options)
	{
		MeshSeparationOptions accepted;
		if (!readSized(options, accepted)) {
			return;
		}
		const auto bounded = [](float value, float min, float max) { return value > 0.0f ? std::clamp(value, min, max) : 0.0f; };
		accepted.noise = bounded(accepted.noise, 0.0f, 1.0f);
		accepted.smoothing = std::min(accepted.smoothing, kMaxSmoothing);
		accepted.frayDepth = bounded(accepted.frayDepth, kMinFraySize, kMaxFraySize);
		accepted.fraySpacing = bounded(accepted.fraySpacing, kMinFraySize, kMaxFraySize);
		accepted.frayWidth = bounded(accepted.frayWidth, 0.0f, kMaxFraySize);
		accepted.frayLength = bounded(accepted.frayLength, 0.0f, kMaxFraySize);
		accepted.frayStrandShare = bounded(accepted.frayStrandShare, 0.0f, 1.0f);
		accepted.frayStrandLength = bounded(accepted.frayStrandLength, 0.0f, kMaxFraySize);
		accepted.frayMaxTriangles = std::min(accepted.frayMaxTriangles, kMaxFrayTriangles);
		m_separationOptions = accepted;
		if (!accepted.enabled) {
			meshsep::restoreShapes(m_separated);
			m_separationDirty = false;
			m_separationState = MeshSeparationState::None;
		}
		requestSeparation();
	}

	void PluginSystem::requestSeparation()
	{
		if (m_separationOptions.enabled && std::any_of(m_springs.begin(), m_springs.end(), [](const auto* spring) { return spring->m_broken; })) {
			m_separationDirty = true;
			m_separationState = MeshSeparationState::Pending;
		}
	}

	bool PluginSystem::updateSeparation()
	{
		if (!m_separationDirty) {
			return false;
		}
		m_separationDirty = false;
		const auto& from = m_separationOptions;
		meshsep::Options options;
		options.noise = from.noise;
		options.seed = from.seed;
		options.smoothing = from.smoothing;
		options.splitWeights = from.splitWeights;
		options.fray = { from.frayDepth, from.fraySpacing, from.frayWidth, from.frayLength, from.frayStrandShare, from.frayStrandLength, from.frayMaxTriangles, from.seed };
		m_separationState = meshsep::separateShapes(m_root.get(), clothBones(), options, m_separated) ? MeshSeparationState::Applied : MeshSeparationState::Failed;
		return true;
	}

	meshsep::ClothBones PluginSystem::clothBones() const
	{
		meshsep::ClothBones out;
		const auto& bones = m_system->getBones();
		for (std::size_t i = 0; i < bones.size(); ++i) {
			out.byName[bones[i]->m_name] = static_cast<int>(i);
		}
		std::vector<std::pair<int, int>> links;
		for (const auto* constraint : m_system->constraints()) {
			const int a = indexOf(constraint->m_boneA);
			const int b = indexOf(constraint->m_boneB);
			if (a < 0 || b < 0) {
				continue;
			}
			const auto* spring = dynamic_cast<const StiffSpringConstraint*>(constraint);
			if (spring && spring->m_broken) {
				out.tornPairs.insert(meshsep::pairKey(a, b));
			} else {
				links.emplace_back(a, b);
			}
		}
		out.group = meshsep::connectedGroups(bones.size(), links);
		return out;
	}

	PluginSystem* createPluginSystem(RE::NiNode* root, const SystemOptions& options)
	{
		SystemOptions accepted;
		if (!root || !readSized(options, accepted)) {
			return nullptr;
		}
		auto* result = new PluginSystem(RE::NiPointer<RE::NiNode>(root), accepted.physicsFile ? accepted.physicsFile : "", accepted.gripFlags);
		if (!result->build()) {
			result->destroy();
			return nullptr;
		}
		return result;
	}
}
