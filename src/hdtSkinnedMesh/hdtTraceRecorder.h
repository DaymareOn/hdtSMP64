#pragma once

#include "hdtBulletHelper.h"
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace hdt
{
	struct SkinnedMeshBone;

	/// What to record, read from the request file dropped into the trace directory.
	struct TraceRequest
	{
		std::string name;    ///< Output file stem, restricted to [A-Za-z0-9_-].
		std::string filter;  ///< Only bones whose name contains this text are recorded; empty records all bones.
		uint32_t steps = 0;  ///< Number of internal fixed steps to record; capped at 36000.
		bool stop = false;   ///< `"stop": true` or `"steps": 0`: ends the running trace; the other fields are unused.
	};

	/// A skinned collision mesh of a system, described once and its posed vertices read each step.
	struct TraceMesh
	{
		std::string name;
		const void* system = nullptr;                  ///< The owning system; its removal ends the trace.
		uint32_t systemIndex = 0;                      ///< Meshes with the same index come from one physics file.
		std::string shared;                            ///< The mesh's <shared> scope: public, internal, external or private.
		std::vector<const btRigidBody*> systemBodies;  ///< The mesh is recorded when one of these is.
		bool perTriangle = false;
		float margin = 0;        ///< Of the per-vertex shape, or of the per-triangle shape.
		float penetration = 0;   ///< Per-triangle shapes only.
		float vertexMargin = 0;  ///< Of the per-vertex shape a per-triangle shape carries, if any.
		std::vector<std::string> tags;
		std::vector<std::string> canCollideWithTags;
		std::vector<std::string> noCollideWithTags;
		std::vector<uint32_t> triangles;   ///< Three vertex indices per triangle collider.
		std::vector<uint32_t> vertices;    ///< Vertex index of each per-vertex collider.
		const float* positions = nullptr;  ///< vertexCount x float[4]: posed position and margin multiplier.
		uint32_t vertexCount = 0;
		const bool* disabled = nullptr;  ///< Read each step: a disabled mesh is neither posed nor collided. Null when the mesh has no such flag.

		/** @brief A bone the mesh names; begin() sets body to its index among the recorded bodies, or -1. */
		struct BoneRef
		{
			std::string name;
			const btRigidBody* rig = nullptr;
			int32_t body = -1;
		};

		/** @brief A bone the mesh is skinned to, as the collision merge credits contacts to it. */
		struct SkinBone : BoneRef
		{
			float weightThreshold = 0;
			bool kinematic = false;
		};
		std::vector<SkinBone> skinBones;
		std::vector<BoneRef> canCollideWithBones;  ///< When not empty, the only bones of another mesh this mesh collides with.
		std::vector<BoneRef> noCollideWithBones;   ///< Bones of another mesh this mesh does not collide with.
		std::vector<uint32_t> vertexBones;         ///< vertexCount x 4 indices into skinBones.
		std::vector<float> vertexWeights;          ///< vertexCount x 4 skin weights, matching vertexBones.
		std::vector<float> vertexFlexible;         ///< Per vertex: the skin weight its simulated bones hold.
		/**
		 * @brief The collision tree's nodes that hold colliders, three values each: first collider, collider count, and 1 when
		 *        the node's whole subtree is kinematic. A collision pass keeps one result, the deepest, per pair of such nodes.
		 */
		std::vector<uint32_t> triangleGroups;
		std::vector<uint32_t> vertexGroups;  ///< As triangleGroups, for the per-vertex colliders.
	};

	/**
	 * @brief Records the world's bodies, constraints and per-step state to disk, so an external solver can replay them.
	 * @details Armed by a JSON request file (`Data/SKSE/Plugins/hdtSMP64/trace/request.json`, fields `name`, `steps`,
	 *          `filter`), which the world polls for only when the config sets `smp.traceRequests`. Writes
	 *          `<name>.json` (bodies, constraints, collision meshes, solver settings, layout) and `<name>.bin` (one
	 *          record per internal step: the bodies, constraints and solver settings that changed since the last
	 *          step, pre-step and post-step body state, the step's contact points and the posed vertices of the
	 *          collision meshes). Calls come from the world's step, under its lock.
	 */
	class TraceRecorder
	{
	public:
		/// Returns true and fills a_request when a request file was found. While a trace runs only a stop request is consumed.
		bool pollRequest(TraceRequest& a_request);

		/// Starts recording the bodies matching the request filter and the constraints that touch them, plus the body on
		/// the other end of each such constraint, marked as a boundary body, and the meshes of every system holding a
		/// recorded body. Returns false and records nothing on failure.
		bool begin(const TraceRequest& a_request, std::vector<RE::BSTSmartPointer<SkinnedMeshBone>> a_bodies, const btAlignedObjectArray<btTypedConstraint*>& a_constraints, const btContactSolverInfo& a_solverInfo, const btVector3& a_gravity, std::vector<TraceMesh> a_meshes = {});

		bool active() const { return m_active; }

		/// Ends the running trace, keeping what was recorded.
		void stop();

		/// Ends the running trace when it reads a mesh of a_system, which is going away.
		void removeSystem(const void* a_system);

		/// Ends the running trace if it records a_body, which is leaving the world and will no longer be stepped.
		void bodyRemoved(const btRigidBody& a_body);

		/// Ends the running trace if it records a_constraint, which is leaving the world and may be destroyed.
		void constraintRemoved(const btTypedConstraint* a_constraint);

		/// The world's wind for the coming stepSimulation; call before beginFrame.
		void setWorldState(bool a_windEnabled, const btVector3& a_windSpeed, float a_windTime);

		/// Starts a stepSimulation call; a_offset is the recentring offset applied to every body, and a_solverInfo the
		/// world's solver settings, which must outlive the frame.
		void beginFrame(const btVector3& a_offset, const btContactSolverInfo& a_solverInfo)
		{
			m_frameOffset = a_offset;
			m_frameSolverInfo = &a_solverInfo;
			++m_frame;
		}

		/// Records the state a fixed step starts from, after the bodies, constraints and solver settings that changed.
		void recordPre(float a_timeStep);

		/// Captures the contact points a_dispatcher holds for the step in progress; call after the solve and before the
		/// manifolds are cleared.
		void recordContacts(btDispatcher* a_dispatcher);

		/// Records the state the step produced, its contacts and the meshes' vertices; finishes the trace after the last step.
		void recordPost();

	private:
		void finish(const char* a_reason);
		void reset();
		void snapshot(const std::vector<btTypedConstraint*>& a_constraints);
		bool writeHeader() const;
		std::string collectChanges();
		std::string describeBody(const SkinnedMeshBone& a_bone, bool a_boundary) const;
		/// a_history adds solver history (the stiff spring's oldDiff), which only the start snapshot carries.
		std::string describeConstraint(btTypedConstraint& a_constraint, bool a_history) const;

		bool m_active = false;
		uint32_t m_pollCounter = 0;
		uint32_t m_stepsRecorded = 0;
		uint32_t m_frame = 0;
		TraceRequest m_request;
		btVector3 m_frameOffset{ 0, 0, 0 };
		btVector3 m_gravity{ 0, 0, 0 };
		bool m_windEnabled = false;
		btVector3 m_windSpeed{ 0, 0, 0 };
		float m_windTime = 0;
		struct WindState
		{
			bool enabled = false;
			btVector3 speed{ 0, 0, 0 };
			float time = 0;
		};
		WindState m_startWind;
		const char* m_ended = "running";
		btContactSolverInfo m_solverInfo;
		const btContactSolverInfo* m_frameSolverInfo = nullptr;
		std::vector<RE::BSTSmartPointer<SkinnedMeshBone>> m_bones;
		std::vector<bool> m_boundary;
		std::unordered_map<const btRigidBody*, int> m_bodyIndex;
		std::vector<std::string> m_bodiesJson;
		std::vector<std::string> m_constraintsJson;
		size_t m_constraintCount = 0;
		std::vector<TraceMesh> m_meshes;
		std::vector<char> m_contactBlock;
		uint64_t m_meshVertexCount = 0;
		uint64_t m_recordStart = 0;  ///< Where the step being recorded starts in the .bin.
		std::vector<btTypedConstraint*> m_constraints;
		/// The last description written of each body, constraint and the solver, to detect what a frame changed.
		std::vector<std::string> m_bodyState;
		std::vector<std::string> m_constraintState;
		std::string m_solverState;
		std::ofstream m_bin;
	};
}
