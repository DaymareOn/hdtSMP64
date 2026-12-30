#pragma once

#include "Profiling.h"
#include "hdtSkinnedMeshSystem.h"
#include "hdtSkyrimSystem.h"
#include "hdtTraceRecorder.h"
#include <BulletCollision/CollisionDispatch/btSimulationIslandManager.h>
#include <BulletDynamics/Dynamics/btDiscreteDynamicsWorldMt.h>

namespace hdt
{
	class SkinnedMeshWorld : protected btDiscreteDynamicsWorldMt
	{
	public:
		SkinnedMeshWorld();
		~SkinnedMeshWorld();

		virtual void addSkinnedMeshSystem(SkinnedMeshSystem* system);
		virtual void removeSkinnedMeshSystem(SkinnedMeshSystem* system);

		void updateConstraintsForBone(SkinnedMeshBone* bone);

		int stepSimulation(btScalar remainingTimeStep, int maxSubSteps = 1,
			btScalar fixedTimeStep = btScalar(1.) / btScalar(60.)) override;

		// @brief Drops the forces, collision pairs and contacts that a stepSimulation ended by an exception leaves behind, and ends the trace.
		void abandonStep() noexcept;

		btVector3& getWind() { return m_windSpeed; }
		const btVector3& getWind() const { return m_windSpeed; }

		void setTraceFrameOffset(const btVector3& a_offset) { m_traceFrameOffset = a_offset; }

	protected:
		std::vector<float> m_timeSteps;

		void readTransform(float timeStep)
		{
			const size_t n = m_systems.size();
			if (n == 0)
				return;

			HDT_ZONE("hdtSMP64::ReadAllTransforms");

			m_timeSteps.resize(n);

			// processSkeletonRoot must be ran synchronously to avoid race issues
			for (size_t i = 0; i < n; ++i)
				m_timeSteps[i] = m_systems[i]->prepareForRead(timeStep);

			tbb::parallel_for(size_t{ 0 }, n, [this](size_t i) {
				m_systems[i]->readTransform(m_timeSteps[i]);
			});
		}

		void writeTransform()
		{
			HDT_ZONE("hdtSMP64::WriteAllTransforms");

			for (size_t i = 0; i < m_systems.size(); ++i) m_systems[i]->writeTransform();
		}

		void applyGravity() override;
		void applyWind(btScalar timeStep);
		void internalSingleStepSimulation(btScalar timeStep) override;
		void stepAndTrace(btScalar timeStep);
		// @brief Runs before each solver step and before the trace records it, so a trace holds the velocities the step starts from.
		virtual void prepareStep(btScalar) {}
		void beginTraceIfRequested();

		void predictUnconstraintMotion(btScalar timeStep) override;
		void integrateTransforms(btScalar timeStep) override;
		void performDiscreteCollisionDetection() override;
		void calculateSimulationIslands() override;
		void solveConstraints(btContactSolverInfo& solverInfo) override;

		std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>> m_systems;

		btVector3 m_windSpeed;       // world windspeed
		btScalar m_windTime = 0.0f;  // wind simulation clock
		bool m_windForcesSet = false;

		TraceRecorder m_trace;
		btVector3 m_traceFrameOffset{ 0, 0, 0 };

	private:
		std::vector<SkinnedMeshBody*> _bodies;
		std::vector<SkinnedMeshShape*> _shapes;
	};
}
