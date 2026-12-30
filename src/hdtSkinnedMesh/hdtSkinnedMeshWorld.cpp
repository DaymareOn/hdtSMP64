#include "hdtSkinnedMeshWorld.h"
#include "Profiling.h"
#include "hdtBoneScaleConstraint.h"
#include "hdtCapsuleCollider.h"
#include "hdtDispatcher.h"
#include "hdtSkinnedMeshAlgorithm.h"
#include "hdtSkinnedMeshShape.h"
#include "hdtSkyrimPhysicsWorld.h"
#include "hdtSkyrimSystem.h"
#include "hdtStepTime.h"
#include <algorithm>
#include <cmath>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace hdt
{
	namespace
	{
		int initBulletTbbAndGetThreadCount()
		{
			auto* scheduler = btGetTBBTaskScheduler();
			btSetTaskScheduler(scheduler);

			int concurrency = std::max(1, scheduler->getMaxNumThreads());

			logger::info("Physics simulation is using {} threads", concurrency);

			return concurrency;
		}

		std::vector<std::string> traceStrings(const auto& a_values)
		{
			std::vector<std::string> strings;
			for (const RE::BSFixedString& value : a_values)
				strings.emplace_back(value.c_str());
			std::sort(strings.begin(), strings.end());
			return strings;
		}

		const char* traceSharedScope(const SkyrimBody* a_body)
		{
			if (!a_body)
				return "public";
			switch (a_body->m_shared) {
			case SkyrimBody::SharedType::SHARED_INTERNAL:
				return "internal";
			case SkyrimBody::SharedType::SHARED_EXTERNAL:
				return "external";
			case SkyrimBody::SharedType::SHARED_PRIVATE:
				return "private";
			default:
				return "public";
			}
		}

		TraceMesh::BoneRef traceBone(const SkinnedMeshBone* a_bone)
		{
			if (!a_bone)
				return {};
			return { a_bone->m_name.c_str(), &a_bone->m_rig };
		}

		std::vector<TraceMesh::BoneRef> traceBones(const std::unordered_set<SkinnedMeshBone*>& a_bones)
		{
			std::vector<TraceMesh::BoneRef> bones;
			for (const SkinnedMeshBone* bone : a_bones)
				bones.push_back(traceBone(bone));
			std::sort(bones.begin(), bones.end(), [](const TraceMesh::BoneRef& a_left, const TraceMesh::BoneRef& a_right) { return a_left.name < a_right.name; });
			return bones;
		}

		void traceColliderGroups(const ColliderTree& a_node, const Collider* a_first, std::vector<uint32_t>& a_groups)
		{
			if (a_node.numCollider)
				a_groups.insert(a_groups.end(), { static_cast<uint32_t>(a_node.cbuf - a_first), a_node.numCollider, a_node.isKinematic ? 1u : 0u });
			for (const ColliderTree& child : a_node.children)
				traceColliderGroups(child, a_first, a_groups);
		}

		TraceMesh describeTraceMesh(SkinnedMeshBody& a_body, const SkinnedMeshSystem* a_system, uint32_t a_systemIndex, const std::vector<RE::BSTSmartPointer<SkinnedMeshBone>>& a_systemBones)
		{
			TraceMesh mesh;
			mesh.name = a_body.m_name.c_str();
			mesh.system = a_system;
			mesh.systemIndex = a_systemIndex;
			const auto* skyrimBody = dynamic_cast<const SkyrimBody*>(&a_body);
			mesh.shared = traceSharedScope(skyrimBody);
			mesh.disabled = skyrimBody ? &skyrimBody->m_disabled : nullptr;
			for (const auto& bone : a_systemBones)
				mesh.systemBodies.push_back(&bone->m_rig);
			mesh.tags = traceStrings(a_body.m_tags);
			mesh.canCollideWithTags = traceStrings(a_body.m_canCollideWithTags);
			mesh.noCollideWithTags = traceStrings(a_body.m_noCollideWithTags);
			mesh.canCollideWithBones = traceBones(a_body.m_canCollideWithBones);
			mesh.noCollideWithBones = traceBones(a_body.m_noCollideWithBones);
			mesh.positions = reinterpret_cast<const float*>(a_body.m_vpos.data());
			mesh.vertexCount = static_cast<uint32_t>(a_body.m_vpos.size());
			for (const SkinnedMeshBody::SkinnedBone& bone : a_body.m_skinnedBones)
				mesh.skinBones.push_back({ traceBone(bone.ptr), bone.weightThreshold, bone.isKinematic });
			for (Vertex& vertex : a_body.m_vertices) {
				for (int influence = 0; influence < static_cast<int>(std::size(vertex.m_weight)); ++influence) {
					mesh.vertexBones.push_back(vertex.getBoneIdx(influence));
					mesh.vertexWeights.push_back(vertex.m_weight[influence]);
				}
				mesh.vertexFlexible.push_back(a_body.flexible(vertex));
			}
			if (!a_body.m_shape)
				return mesh;
			PerVertexShape* vertexShape = a_body.m_shape->asPerVertexShape();
			if (PerTriangleShape* triangleShape = a_body.m_shape->asPerTriangleShape()) {
				mesh.perTriangle = true;
				mesh.margin = triangleShape->m_shapeProp.margin;
				mesh.penetration = triangleShape->m_shapeProp.penetration;
				for (const Collider& collider : triangleShape->m_colliders)
					mesh.triangles.insert(mesh.triangles.end(), { collider.vertices[0], collider.vertices[1], collider.vertices[2] });
				traceColliderGroups(triangleShape->m_tree, triangleShape->m_colliders.data(), mesh.triangleGroups);
				if (vertexShape)
					mesh.vertexMargin = vertexShape->m_shapeProp.margin;
			} else if (vertexShape) {
				mesh.margin = vertexShape->m_shapeProp.margin;
			}
			if (vertexShape) {
				for (const Collider& collider : vertexShape->m_colliders)
					mesh.vertices.push_back(collider.vertex);
				traceColliderGroups(vertexShape->m_tree, vertexShape->m_colliders.data(), mesh.vertexGroups);
			}
			return mesh;
		}
	}

	SkinnedMeshWorld::SkinnedMeshWorld() :
		btDiscreteDynamicsWorldMt(
			nullptr,
			nullptr,
			// Pool of regular sequential solvers one per hardware thread.
			// Each island gets dispatched to a free solver on any thread.
			new btConstraintSolverPoolMt(
				initBulletTbbAndGetThreadCount()),
			nullptr,  // no Mt solver, avoids btBatchedConstraints entirely (we are not designed for that yet)
			nullptr)
	{
		m_windSpeed = _mm_setzero_ps();

		auto collisionConfiguration = new btDefaultCollisionConfiguration;
		auto collisionDispatcher = new CollisionDispatcher(collisionConfiguration);

		m_dispatcher1 = collisionDispatcher;
		m_broadphasePairCache = new btDbvtBroadphase();
	}

	SkinnedMeshWorld::~SkinnedMeshWorld()
	{
		m_trace.stop();
		for (auto system : m_systems) {
			for (size_t i = 0; i < system->m_meshes.size(); ++i)
				removeCollisionObject(system->m_meshes[i].get());

			for (size_t i = 0; i < system->m_constraints.size(); ++i)
				if (system->m_constraints[i]->m_constraint)
					removeConstraint(system->m_constraints[i]->m_constraint);

			for (size_t i = 0; i < system->m_bones.size(); ++i)
				removeRigidBody(&system->m_bones[i]->m_rig);

			for (auto i : system->m_constraintGroups)
				for (auto j : i->m_constraints)
					if (j->m_constraint)
						removeConstraint(j->m_constraint);
		}

		m_systems.clear();

		auto solver = m_constraintSolver;
		m_constraintSolver = nullptr;
		delete solver;
	}

	void SkinnedMeshWorld::addSkinnedMeshSystem(SkinnedMeshSystem* system)
	{
		if (std::find(m_systems.begin(), m_systems.end(), system) != m_systems.end()) {
			return;
		}

		system->resetWorldContacts();
		m_systems.push_back(hdt::make_smart(system));
		m_windForcesSet = true;  // a system that was in the world before can still hold some
		for (size_t i = 0; i < system->m_meshes.size(); ++i) {
			addCollisionObject(system->m_meshes[i].get(), 1, 1);
		}

		for (size_t i = 0; i < system->m_bones.size(); ++i) {
			system->m_bones[i]->m_rig.setActivationState(DISABLE_DEACTIVATION);
			// 0,0 mask disables the collision of this object on Bullet.
			addRigidBody(&system->m_bones[i]->m_rig, 0, 0);
		}

		for (auto i : system->m_constraintGroups)
			for (auto j : i->m_constraints)
				addConstraint(j->m_constraint, true);

		for (size_t i = 0; i < system->m_constraints.size(); ++i) {
			addConstraint(system->m_constraints[i]->m_constraint, true);
		}

		// -10 allows RESET_PHYSICS down the calls. But equality with a float?...
		system->readTransform(system->prepareForRead(RESET_PHYSICS));

		system->m_world = this;
	}

	void SkinnedMeshWorld::removeSkinnedMeshSystem(SkinnedMeshSystem* system)
	{
		auto idx = std::find(m_systems.begin(), m_systems.end(), system);
		if (idx == m_systems.end())
			return;

		m_trace.removeSystem(system);

		for (auto i : system->m_constraintGroups)
			for (auto j : i->m_constraints)
				if (j->m_constraint) {
					m_trace.constraintRemoved(j->m_constraint);
					removeConstraint(j->m_constraint);
				}

		for (size_t i = 0; i < system->m_meshes.size(); ++i) {
			removeCollisionObject(system->m_meshes[i].get());
		}
		for (size_t i = 0; i < system->m_constraints.size(); ++i) {
			if (system->m_constraints[i]->m_constraint) {
				m_trace.constraintRemoved(system->m_constraints[i]->m_constraint);
				removeConstraint(system->m_constraints[i]->m_constraint);
			}
		}
		for (size_t i = 0; i < system->m_bones.size(); ++i) {
			m_trace.bodyRemoved(system->m_bones[i]->m_rig);
			removeRigidBody(&system->m_bones[i]->m_rig);
		}

		std::swap(*idx, m_systems.back());
		m_systems.pop_back();

		system->m_world = nullptr;
	}

	void SkinnedMeshWorld::updateConstraintsForBone(SkinnedMeshBone* bone)
	{
		if (!bone)
			return;

		int numConstraints = int(m_constraints.size());
		for (int i = 0; i < numConstraints; i++) {
			btTypedConstraint* constraint = m_constraints[i];

			if (&constraint->getRigidBodyA() == &bone->m_rig ||
				&constraint->getRigidBodyB() == &bone->m_rig) {
				bool bothKinematic = constraint->getRigidBodyA().isStaticOrKinematicObject() &&
				                     constraint->getRigidBodyB().isStaticOrKinematicObject();

				constraint->setEnabled(!bothKinematic);
			}
		}
	}

	void SkinnedMeshWorld::beginTraceIfRequested()
	{
		const auto* world = hdt::SkyrimPhysicsWorld::get();
		m_trace.setWorldState(world->m_enableWind, m_windSpeed, m_windTime);
		TraceRequest request;
		if (world->m_traceRequests && m_trace.pollRequest(request)) {
			if (request.stop) {
				m_trace.stop();
			} else {
				std::vector<RE::BSTSmartPointer<SkinnedMeshBone>> bones;
				std::vector<TraceMesh> meshes;
				for (uint32_t i = 0; i < m_systems.size(); ++i) {
					bones.insert(bones.end(), m_systems[i]->m_bones.begin(), m_systems[i]->m_bones.end());
					for (auto& body : m_systems[i]->m_meshes)
						meshes.push_back(describeTraceMesh(*body, m_systems[i].get(), i, m_systems[i]->m_bones));
				}
				m_trace.begin(request, std::move(bones), m_constraints, getSolverInfo(), m_gravity, std::move(meshes));
			}
		}
		m_trace.beginFrame(m_traceFrameOffset, getSolverInfo());
	}

	void SkinnedMeshWorld::stepAndTrace(btScalar timeStep)
	{
		prepareStep(timeStep);
		m_trace.recordPre(timeStep);
		internalSingleStepSimulation(timeStep);
		m_trace.recordPost();
	}

	int SkinnedMeshWorld::stepSimulation(btScalar remainingTimeStep, int, btScalar fixedTimeStep)
	{
		HDT_ZONE("hdtSMP64::StepSimulation");

		applyGravity();
		if (hdt::SkyrimPhysicsWorld::get()->m_enableWind)
			applyWind(remainingTimeStep);

		beginTraceIfRequested();

		const float simulatedTime = remainingTimeStep;
		while (remainingTimeStep > fixedTimeStep) {
			stepAndTrace(fixedTimeStep);
			remainingTimeStep -= fixedTimeStep;
		}

		// Note: We are taking a final variable-sized step for the remaining time.
		// Because Bullet's constraint solvers (ERP/CFM) are sensitive to delta-time,
		// this variable tick can cause constraints to behave a bit differently
		// (appearing more stiff or damping differently at various framerates).
		if (remainingTimeStep > kMinStepTime)
			stepAndTrace(remainingTimeStep);
		// Order matters: the world has the last word, so a capsule or a spring cannot leave a bone behind a wall.
		for (auto& system : m_systems)
			if (system->m_capsuleCollisions)
				CapsuleColliders::instance().project(*system, m_traceFrameOffset);
		for (auto& system : m_systems)
			system->projectHardLimits();
		for (auto& system : m_systems)
			system->projectWorldContacts(m_traceFrameOffset, simulatedTime);
		clearForces();

		_bodies.clear();
		_shapes.clear();

		return 0;
	}

	void SkinnedMeshWorld::abandonStep() noexcept
	{
		clearForces();
		auto* dispatcher = static_cast<CollisionDispatcher*>(m_dispatcher1);
		dispatcher->m_pairs.clear();
		dispatcher->clearAllManifold();
		m_trace.stop();
	}

	void SkinnedMeshWorld::internalSingleStepSimulation(btScalar timeStep)
	{
		HDT_ZONE("hdtSMP64::InternalSingleStep");

		btDiscreteDynamicsWorldMt::internalSingleStepSimulation(timeStep);
	}

	// --Todo: This, and the systems related to it, can be optimized a bit more. I WILL BE BACK...
	// This optimizes Bullet's broadphase by removing tons of redudent work. We don't use persistent manifolds,
	// we don't have static objects, etc..
	// HOWEVER: If we ever add non-skinned Bullet collision objects, or make (0,0) bodies participate in
	// broadphase queries/collision, this optimization must be revisited.
	void SkinnedMeshWorld::performDiscreteCollisionDetection()
	{
		BT_PROFILE("performDiscreteCollisionDetection");
		HDT_ZONE("hdtSMP64::CollisionDetection");

		for (auto& system : m_systems) {
			system->internalUpdate();
		}

		btDispatcherInfo& dispatchInfo = getDispatchInfo();

		for (int i = 0; i < m_collisionObjects.size(); i++) {
			btCollisionObject* colObj = m_collisionObjects[i];
			btBroadphaseProxy* proxy = colObj->getBroadphaseHandle();

			if (proxy->m_collisionFilterGroup == 0 && proxy->m_collisionFilterMask == 0)
				continue;

			btVector3 minAabb, maxAabb;
			colObj->getCollisionShape()->getAabb(colObj->getWorldTransform(), minAabb, maxAabb);

			m_broadphasePairCache->setAabb(proxy, minAabb, maxAabb, m_dispatcher1);
		}

		m_broadphasePairCache->calculateOverlappingPairs(m_dispatcher1);

		if (m_dispatcher1) {
			m_dispatcher1->dispatchAllCollisionPairs(m_broadphasePairCache->getOverlappingPairCache(), dispatchInfo, m_dispatcher1);
		}
	}

	void SkinnedMeshWorld::applyGravity()
	{
		for (auto& i : m_systems) {
			for (auto& j : i->m_bones) {
				auto body = &j->m_rig;
				if (m_windForcesSet) {
					j->m_windForce.setZero();
				}
				if (!body->isStaticOrKinematicObject() && !(body->getFlags() & BT_DISABLE_WORLD_GRAVITY)) {
					body->setGravity(m_gravity * j->m_gravityFactor);
				}
			}
		}

		m_windForcesSet = false;
		btDiscreteDynamicsWorldMt::applyGravity();
	}

	void SkinnedMeshWorld::applyWind(btScalar timeStep)
	{
		constexpr btScalar kMaxFrameStep = 0.1f;
		constexpr btScalar kTimeWrap = 4096.0f;
		constexpr btScalar kResponseToBodyVelocity = 0.08f;
		constexpr btScalar kGustSpeedPerForce = 7.0f;
		constexpr btScalar kMinGustSpeed = 180.0f;
		constexpr btScalar kMaxGustSpeed = 1200.0f;
		constexpr btScalar kCrosswindTimeScale = 0.004f;
		constexpr btScalar kVerticalPhaseScale = 0.006f;
		constexpr btScalar kPressureCenterOffset = 0.8f;

		BT_PROFILE("HDTSMP_applyWind");
		HDT_ZONE("hdtSMP64::ApplyWind");

		const btScalar windMagnitude = m_windSpeed.length();
		if (btFuzzyZero(windMagnitude))
			return;

		m_windTime += clampScalar(timeStep, 0.0f, kMaxFrameStep);
		if (m_windTime > kTimeWrap)
			m_windTime -= kTimeWrap;

		m_windForcesSet = true;
		const btVector3 windDirection = m_windSpeed / windMagnitude;
		const btVector3 up(0.0f, 0.0f, 1.0f);
		btVector3 side = windDirection.cross(up);
		if (btFuzzyZero(side.length2())) {
			side = btVector3(1.0f, 0.0f, 0.0f);
		} else {
			side.normalize();
		}

		const btScalar gustSpeed = clampScalar(windMagnitude * kGustSpeedPerForce, kMinGustSpeed, kMaxGustSpeed);

		for (auto& i : m_systems) {
			auto system = static_cast<SkyrimSystem*>(i.get());
			if (btFuzzyZero(system->m_windFactor))  // skip any systems that aren't affected by wind
				continue;
			for (auto& j : i->m_bones) {
				auto body = &j->m_rig;
				if (body->isStaticOrKinematicObject() || btFuzzyZero(j->m_windFactor))
					continue;

				const btScalar windFactor = j->m_windFactor * system->m_windFactor;
				const btVector3 origin = body->getWorldTransform().getOrigin();
				// Move gust phases downwind so stronger wind carries the same gust across bones faster
				const btScalar advectedTime = m_windTime - origin.dot(windDirection) / gustSpeed - origin.dot(side) * kCrosswindTimeScale;
				const btScalar verticalPhase = origin.getZ() * kVerticalPhaseScale;

				const btScalar longGust = std::sin(advectedTime * 0.55f + verticalPhase * 0.35f);
				const btScalar midGust = std::sin(advectedTime * 1.35f + verticalPhase + longGust * 0.5f);
				const btScalar flutter = std::sin(advectedTime * 4.15f + verticalPhase * 2.2f + midGust);
				const btScalar gustPulse = 0.5f + 0.5f * std::sin(advectedTime * 0.85f + verticalPhase * 0.6f);
				const btScalar gustBurst = gustPulse * gustPulse;
				const btScalar gustScale = clampScalar(0.68f + longGust * 0.18f + midGust * 0.12f + flutter * 0.06f + gustBurst * 0.45f, 0.35f, 1.55f);

				const btScalar relativeScale = clampScalar((m_windSpeed - body->getLinearVelocity() * kResponseToBodyVelocity).dot(windDirection) / windMagnitude,
					0.0f,
					1.4f);

				const btScalar baseMagnitude = windMagnitude * windFactor;
				const btScalar sidewaysFlutter = (midGust * 0.13f + flutter * 0.06f + gustBurst * 0.04f) * baseMagnitude;
				const btScalar verticalFlutter = (std::sin(advectedTime * 1.9f + verticalPhase * 1.4f) * 0.018f + flutter * 0.01f) * baseMagnitude;

				const btVector3 windForce =
					m_windSpeed * windFactor * gustScale * relativeScale +
					side * sidewaysFlutter +
					up * verticalFlutter;

				const btVector3 pressureOffset = (side * midGust + up * (0.35f + flutter * 0.25f)) * kPressureCenterOffset;
				j->m_windForce = windForce;
				body->applyForce(windForce, pressureOffset * j->m_windTwist);
			}
		}
	}

	void SkinnedMeshWorld::predictUnconstraintMotion(btScalar timeStep)
	{
		HDT_ZONE("hdtSMP64::PredictUnconstraintMotion");

		struct UpdaterPredictUnconstraintMotion : public btIParallelForBody
		{
			btScalar timeStep;
			btRigidBody** rigidBodies;

			void forLoop(int iBegin, int iEnd) const BT_OVERRIDE
			{
				for (int i = iBegin; i < iEnd; ++i) {
					btRigidBody* body = rigidBodies[i];

					// not realistic, just an approximate
					if (!body->isStaticOrKinematicObject())
						body->applyDamping(timeStep);

					body->predictIntegratedTransform(timeStep, body->getInterpolationWorldTransform());
				}
			}
		};

		if (m_nonStaticRigidBodies.size() > 0) {
			UpdaterPredictUnconstraintMotion update;
			update.timeStep = timeStep;
			update.rigidBodies = &m_nonStaticRigidBodies[0];

			const int grainSize = 100;
			btParallelFor(0, m_nonStaticRigidBodies.size(), grainSize, update);
		}
	}

	void SkinnedMeshWorld::integrateTransforms(btScalar timeStep)
	{
		HDT_ZONE("hdtSMP64::IntegrateTransforms");

		for (int i = 0; i < m_collisionObjects.size(); ++i) {
			auto body = m_collisionObjects[i];
			if (body->isKinematicObject()) {
				btTransformUtil::integrateTransform(
					body->getWorldTransform(),
					body->getInterpolationLinearVelocity(),
					body->getInterpolationAngularVelocity(),
					timeStep,
					body->getInterpolationWorldTransform());
				body->setWorldTransform(body->getInterpolationWorldTransform());
			}
		}

		btVector3 limitMin(-1e+9f, -1e+9f, -1e+9f);
		btVector3 limitMax(1e+9f, 1e+9f, 1e+9f);
		for (int i = 0; i < m_nonStaticRigidBodies.size(); i++) {
			btRigidBody* body = m_nonStaticRigidBodies[i];
			auto lv = body->getLinearVelocity();
			lv.setMax(limitMin);
			lv.setMin(limitMax);
			body->setLinearVelocity(lv);

			auto av = body->getAngularVelocity();
			av.setMax(limitMin);
			av.setMin(limitMax);
			body->setAngularVelocity(av);
		}

		btDiscreteDynamicsWorldMt::integrateTransforms(timeStep);
	}

	void SkinnedMeshWorld::calculateSimulationIslands()
	{
		BT_PROFILE("calculateSimulationIslands");
		getSimulationIslandManager()->updateActivationState(getCollisionWorld(), getCollisionWorld()->getDispatcher());

		auto unionFind = &getSimulationIslandManager()->getUnionFind();

		for (int i = 0; i < m_predictiveManifolds.size(); i++) {
			btPersistentManifold* manifold = m_predictiveManifolds[i];
			const btCollisionObject* colObj0 = manifold->getBody0();
			const btCollisionObject* colObj1 = manifold->getBody1();
			if (((colObj0) && (!(colObj0)->isStaticOrKinematicObject())) &&
				((colObj1) && (!(colObj1)->isStaticOrKinematicObject()))) {
				unionFind->unite((colObj0)->getIslandTag(), (colObj1)->getIslandTag());
			}
		}

		int numConstraints = int(m_constraints.size());
		for (int i = 0; i < numConstraints; i++) {
			btTypedConstraint* constraint = m_constraints[i];
			if (constraint->isEnabled()) {
				const btRigidBody* colObj0 = &constraint->getRigidBodyA();
				const btRigidBody* colObj1 = &constraint->getRigidBodyB();
				if (((colObj0) && (!(colObj0)->isStaticOrKinematicObject())) &&
					((colObj1) && (!(colObj1)->isStaticOrKinematicObject()))) {
					unionFind->unite((colObj0)->getIslandTag(), (colObj1)->getIslandTag());
				}
			}
		}

		// If two dynamic bones are colliding, they MUST be processed by the same island! Without this the solver will cause an
		// EXCEPTION_ACCESS_VIOLATION reading m_tmpSolverBodyPool :(
		btDispatcher* dispatcher = getCollisionWorld()->getDispatcher();
		int numManifolds = dispatcher->getNumManifolds();
		for (int i = 0; i < numManifolds; i++) {
			btPersistentManifold* manifold = dispatcher->getManifoldByIndexInternal(i);

			// Only unite if they are actively generating contact points
			if (manifold->getNumContacts() > 0) {
				const btCollisionObject* colObj0 = static_cast<const btCollisionObject*>(manifold->getBody0());
				const btCollisionObject* colObj1 = static_cast<const btCollisionObject*>(manifold->getBody1());

				if (((colObj0) && (!(colObj0)->isStaticOrKinematicObject())) &&
					((colObj1) && (!(colObj1)->isStaticOrKinematicObject()))) {
					unionFind->unite((colObj0)->getIslandTag(), (colObj1)->getIslandTag());
				}
			}
		}

		getSimulationIslandManager()->storeIslandActivationState(getCollisionWorld());
	}

	// Island-based constraint solving...
	// btDiscreteDynamicsWorldMt::solveConstraints decomposes the world into independent
	// simulation islands and dispatches each to a solver from the pool on separate threads.
	void SkinnedMeshWorld::solveConstraints(btContactSolverInfo& solverInfo)
	{
		BT_PROFILE("solveConstraints");
		HDT_ZONE("hdtSMP64::SolveConstraints");
		if (!m_collisionObjects.size())
			return;

		// Kinematic objects should never be able to collide, or move. Because: They're kinematic?
		// This avoids broken configs, API misuse - etc. Better to check it every cycle for safety
		for (int i = 0; i < m_constraints.size(); i++) {
			btTypedConstraint* constraint = m_constraints[i];
			if (constraint->isEnabled()) {
				if (constraint->getRigidBodyA().isStaticOrKinematicObject() &&
					constraint->getRigidBodyB().isStaticOrKinematicObject()) {
					constraint->setEnabled(false);
				}
			}
		}

		btDiscreteDynamicsWorldMt::solveConstraints(solverInfo);
		m_trace.recordContacts(m_dispatcher1);

		// the HDT manifolds are still recreated every frame, clear to prevent stale data.
		static_cast<CollisionDispatcher*>(m_dispatcher1)->clearAllManifold();
	}
}
