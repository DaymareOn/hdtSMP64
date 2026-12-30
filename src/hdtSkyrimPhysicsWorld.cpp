#include "hdtSkyrimPhysicsWorld.h"
#include "PluginGrip.h"
#include "PluginInterfaceImpl.h"
#include "Profiling.h"
#include "WeatherManager.h"
#include "hdtCapsuleCollider.h"
#include "hdtPhysicsProfiler.h"
#include "hdtSkinnedMesh/hdtStepTime.h"
#include "hdtWorldContact.h"

#include <LinearMath/btQuickprof.h>

namespace hdt
{
	static const float* timeStamp = (float*)0x12E355C;

	SkyrimPhysicsWorld::SkyrimPhysicsWorld(void)
	{
		gDisableDeactivation = true;
		setGravity(btVector3(0, 0, -9.8f * scaleSkyrim));

		// https://github.com/bulletphysics/bullet3/blob/master/src/BulletDynamics/ConstraintSolver/btContactSolverInfo.h

		getSolverInfo().m_friction = 0;

		// This should be enabled by default, but just for clarity I put it here too
		getSolverInfo().m_splitImpulse = true;

		// Set a very low threshold so even micro-penetrations use Split Impulse
		// Too low might cause weird visuals - default is -0.04f
		getSolverInfo().m_splitImpulsePenetrationThreshold = -0.01f;

		// Default ERP2 is 0.2
		// From Bullet: error reduction for non-contact constraints
		getSolverInfo().m_erp2 = 0.15f;

		// constraint force mixing for contacts and non-contacts
		// Adds "sponginess" to collisions to absorb the constant recalculations
		// Default is 0
		getSolverInfo().m_globalCfm = 0.001f;

		// Ignore Bounciness (Restitution) on slow micro-collisions
		// If objects are moving slower than this, they will not bounce at all.
		// The default is 0.2f, but putting this here since it's very noteworthy!
		getSolverInfo().m_restitutionVelocityThreshold = 0.2f;

		// Default is = SOLVER_USE_WARMSTARTING | SOLVER_SIMD;
		// But we don't even use warm starts since we delete the manifolds every frame
		// SOLVER_SIMD nets a small performance uplift
		// SOLVER_RANDMIZE_ORDER is also possible, but I clocked a pretty heavy performance hit. Maybe make it a config option
		getSolverInfo().m_solverMode = SOLVER_SIMD;
		getSolverInfo().m_leastSquaresResidualThreshold = 0.0001f;

		m_averageInterval = m_timeTick;
		m_accumulatedInterval = 0;
	}

	void SkyrimPhysicsWorld::setProfilerCapture(bool a_enabled, std::uint64_t a_sampleFrames, std::uint64_t a_printFrames)
	{
		auto simulationLock = lockSimulation();
		physicsprofiler::setCapture(a_enabled, a_sampleFrames, a_printFrames);
	}

	SkyrimPhysicsWorld::~SkyrimPhysicsWorld(void) noexcept
	{
	}

	//void hdtSkyrimPhysicsWorld::suspend()
	//{
	//	m_suspended++;
	//}

	//void hdtSkyrimPhysicsWorld::resume()
	//{
	//	--m_suspended;
	//}

	//void hdtSkyrimPhysicsWorld::switchToSeperateClock()
	//{
	//	m_lock.lock();
	//	m_useSeperatedClock = true;
	//	m_timeLastUpdate = clock()*0.001;
	//	m_lock.unlock();
	//}

	//void hdtSkyrimPhysicsWorld::switchToInternalClock()
	//{
	//	m_lock.lock();
	//	m_useSeperatedClock = false;
	//	m_timeLastUpdate = *timeStamp;
	//	m_lock.unlock();
	//}

	SkyrimPhysicsWorld* SkyrimPhysicsWorld::get()
	{
		static SkyrimPhysicsWorld g_World;
		return &g_World;
	}

	void SkyrimPhysicsWorld::doUpdate(float interval)
	{
		HDT_ZONE("hdtSMP64::DoUpdate");

		_MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);

		// Time passed since last computation
		m_accumulatedInterval += interval;

		// Exponential average - becomes the tick; the tick equals the average interval when the interval is stable.
		m_averageInterval += (interval - m_averageInterval) * .125f;

		// No need to calculate physics if there is no active skeleton, unless a plugin asked for the simulation to run.
		if (!disabled && (hdt::ActorManager::instance()->activeSkeletons || g_pluginInterface.simulationRequested())) {
			// The tick is the given time for each computation substep. We set it to the average fps
			// to have one average computation each frame when everything is usual.
			// In case of poor fps, we set it to the configured minimum engine value (60 Hz),
			// to still allow a physics with max increments of 1/60s.
			const auto tick = std::min(m_averageInterval, m_timeTick);

			// No need to calculate physics when too little time has passed (time exceptionally short since last computation).
			// This magic value directly impacts the number of computations and the time cost of the mod...
			if (m_accumulatedInterval * 2.0f > tick) {
				// The interval is limited to a configurable number of substeps, by default 4.
				// Additional substeps happens when there is a very sudden slowdown, or when fps is lower than min-fps,
				// we have to compute for the passed time we haven't computed.
				// n substeps means that when instant fps is n times lower than usual current fps, we stop computing.
				// So, we guarantee no jitter for fps greater than min-fps / maxSubsteps.
				// For example, if min-fps = 60 and maxSubsteps = 4, we guarantee no jitter for 15+ fps,
				// at the cost of additional simulations.
				const auto remainingTimeStep = std::min(m_accumulatedInterval, tick * m_maxSubSteps);

				WorldContactSampler::update(m_accumulatedInterval, m_systems);
				CapsuleColliders::instance().update(m_accumulatedInterval);

				readTransform(remainingTimeStep);

				m_resetPc -= m_resetPc > 0;

				m_tasks.run([this, interval, tick, remainingTimeStep] { doUpdate2ndStep(interval, tick, remainingTimeStep); });

				HDT_FRAME("hdtSMP64.Tick");
				HDT_PLOT("hdtSMP64/Systems", static_cast<int64_t>(m_systems.size()));
				HDT_PLOT("hdtSMP64/RigidBodies", static_cast<int64_t>(m_nonStaticRigidBodies.size()));
				HDT_PLOT("hdtSMP64/ActiveSkeletons", static_cast<int64_t>(ActorManager::instance()->activeSkeletons));
			}
		} else {
			CapsuleColliders::instance().forgetMotion();
		}
	}

	void SkyrimPhysicsWorld::doUpdate2ndStep(float, const float tick, const float remainingTimeStep)
	{
		if (m_suspended)
			return;

		std::lock_guard<decltype(m_lock)> l(m_lock);

		HDT_ZONE("hdtSMP64::PhysicsStep");

		_MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);

		LARGE_INTEGER ticks;
		int64_t startTime = 0;
		if (m_doMetrics) {
			QueryPerformanceCounter(&ticks);
			startTime = ticks.QuadPart;
		}

		// An exception that left this task would be rethrown by m_tasks.wait() and end the game.
		try {
			runStep(tick, remainingTimeStep);
			m_stepFailed = false;
		} catch (const std::exception& e) {
			reportStepFailure(e.what());
		} catch (...) {
			reportStepFailure("unknown exception");
		}

		if (m_doMetrics) {
			QueryPerformanceCounter(&ticks);
			int64_t endTime = ticks.QuadPart;
			QueryPerformanceFrequency(&ticks);
			// float ticks_per_ms = static_cast<float>(ticks.QuadPart) * 1e-3;
			float lastProcessingTime = (endTime - startTime) / static_cast<float>(ticks.QuadPart) * 1e3f;
			m_2ndStepAverageProcessingTime = (m_2ndStepAverageProcessingTime + lastProcessingTime) * 0.5f;
		}

		physicsprofiler::advanceFrame();
	}

	void SkyrimPhysicsWorld::runStep(const float tick, const float remainingTimeStep)
	{
		g_pluginInterface.onPreStep({ getCollisionObjectArray(), remainingTimeStep });

		{
			BT_PROFILE("HDTSMP_doUpdate2ndStep");
			updateActiveState();
			const auto offset = applyTranslationOffset();
			const auto finish = [&] {
				restoreTranslationOffset(offset);
				GripService::instance().endFrame();
				m_accumulatedInterval = 0;
			};
			try {
				setTraceFrameOffset(offset);
				if (const float simulated = simulatedTime(remainingTimeStep, tick); simulated > 0.0f) {
					GripService::instance().beginFrame(simulated, offset, m_systems);
				}
				stepSimulation(remainingTimeStep, 0, tick);
			} catch (...) {
				finish();
				m_pendingTransformUpdate = false;
				abandonStep();
				throw;
			}
			finish();
			m_pendingTransformUpdate = true;
		}

		g_pluginInterface.onPostStep({ getCollisionObjectArray(), remainingTimeStep });
	}

	void SkyrimPhysicsWorld::reportStepFailure(const char* reason)
	{
		if (!std::exchange(m_stepFailed, true)) {
			logger::error("Physics step failed: {}. Further failures are not logged until a step succeeds.", reason);
		}
	}

	void SkyrimPhysicsWorld::prepareStep(btScalar timeStep)
	{
		GripService::instance().pull(timeStep);
	}

	std::unique_lock<std::mutex> SkyrimPhysicsWorld::lockSimulation()
	{
		m_tasks.wait();
		return std::unique_lock(m_lock);
	}

	btVector3 SkyrimPhysicsWorld::applyTranslationOffset()
	{
		struct Sum
		{
			btVector3 origins{ 0, 0, 0 };
			int count = 0;
		};
		// Summed per system, so that the result does not depend on how the threads share the work.
		std::vector<Sum> sums(m_systems.size());
		tbb::parallel_for(size_t{ 0 }, sums.size(), [&](size_t i) {
			Sum sum;
			for (const auto& bone : m_systems[i]->getBones()) {
				const btVector3& origin = bone->m_rig.getWorldTransform().getOrigin();
				if (std::isfinite(origin.length2())) {
					sum.origins += origin;
					++sum.count;
				}
			}
			sums[i] = sum;
		});

		Sum total;
		for (const Sum& sum : sums) {
			total.origins += sum.origins;
			total.count += sum.count;
		}
		if (total.count == 0) {
			return total.origins;
		}
		const btVector3 center = total.origins / static_cast<btScalar>(total.count);
		moveBones(-center);
		return center;
	}

	void SkyrimPhysicsWorld::restoreTranslationOffset(const btVector3& offset)
	{
		moveBones(offset);
	}

	void SkyrimPhysicsWorld::moveBones(const btVector3& offset) noexcept
	{
		tbb::parallel_for(size_t{ 0 }, m_systems.size(), [&](size_t i) {
			for (const auto& bone : m_systems[i]->getBones()) {
				bone->m_rig.getWorldTransform().getOrigin() += offset;
			}
		});
	}

	void SkyrimPhysicsWorld::setWind(const RE::NiPoint3& a_point, float a_scale, uint32_t a_smoothingSamples)
	{
		if (a_smoothingSamples == 0) {
			logger::error("setWind a_smoothingSamples must be > 0; values ignored");
			return;
		}
		const auto oldValueWeight = a_smoothingSamples - 1;
		if (!btFuzzyZero((m_windSpeed - btVector3(a_point.x, a_point.y, a_point.z)).length())) {
			m_windSpeed.setValue((oldValueWeight * m_windSpeed.getX() + a_point.x * a_scale) / a_smoothingSamples, (oldValueWeight * m_windSpeed.getY() + a_point.y * a_scale) / a_smoothingSamples, (oldValueWeight * m_windSpeed.getZ() + a_point.z * a_scale) / a_smoothingSamples);
			logger::debug(
				"Wind Speed now ({:.2f}, {:.2f}, {:.2f}), target ({:.2f}, {:.2f}, {:.2f}) using {} samples.",
				m_windSpeed.getX(),
				m_windSpeed.getY(),
				m_windSpeed.getZ(),
				a_point.x * a_scale,
				a_point.y * a_scale,
				a_point.z * a_scale,
				a_smoothingSamples);
		}
	}

	void SkyrimPhysicsWorld::updateActiveState()
	{
		struct Group
		{
			std::unordered_set<RE::BSFixedString> tags;
			std::unordered_map<RE::BSFixedString, std::vector<SkyrimBody*>> list;
		};

		std::unordered_map<RE::NiNode*, Group> maps;

		RE::BSFixedString invalidString;
		for (auto& i : m_systems) {
			auto system = static_cast<SkyrimSystem*>(i.get());
			auto& map = maps[system->m_skeleton.get()];
			for (auto& j : system->meshes()) {
				auto shape = static_cast<SkyrimBody*>(j.get());
				if (!shape)
					continue;

				if (shape->m_disableTag == invalidString) {
					for (auto& k : shape->m_tags)
						map.tags.insert(k);
				} else {
					map.list[shape->m_disableTag].push_back(shape);
				}
			}
		}

		for (auto& i : maps) {
			for (auto& j : i.second.list) {
				if (i.second.tags.find(j.first) != i.second.tags.end()) {
					for (auto& k : j.second)
						k->m_disabled = true;
				} else if (j.second.size()) {
					std::sort(j.second.begin(), j.second.end(), [](SkyrimBody* a, SkyrimBody* b) {
						if (a->m_disablePriority != b->m_disablePriority)
							return a->m_disablePriority > b->m_disablePriority;
						return a < b;
					});

					for (auto& k : j.second)
						k->m_disabled = true;
					j.second[0]->m_disabled = false;
				}
			}
		}
	}

	void SkyrimPhysicsWorld::addSkinnedMeshSystem(SkinnedMeshSystem* system)
	{
		std::lock_guard<decltype(m_lock)> l(m_lock);
		auto s = dynamic_cast<SkyrimSystem*>(system);
		if (!s)
			return;

		s->m_initialized = false;
		SkinnedMeshWorld::addSkinnedMeshSystem(system);
	}

	void SkyrimPhysicsWorld::removeSkinnedMeshSystem(SkinnedMeshSystem* system)
	{
		std::lock_guard<decltype(m_lock)> l(m_lock);

		removeSystemLocked(system);
	}

	void SkyrimPhysicsWorld::removeSystemLocked(SkinnedMeshSystem* system)
	{
		if (const auto* skyrim = dynamic_cast<SkyrimSystem*>(system)) {
			GripService::instance().releaseSystem(skyrim->m_gripId);
		}
		SkinnedMeshWorld::removeSkinnedMeshSystem(system);
	}

	void SkyrimPhysicsWorld::removeSystemByNode(void* root)
	{
		std::lock_guard<decltype(m_lock)> l(m_lock);

		for (int i = 0; i < m_systems.size();) {
			RE::BSTSmartPointer<SkyrimSystem> s = hdt::make_smart(dynamic_cast<SkyrimSystem*>(m_systems[i].get()));
			if (s && s->m_skeleton == root) {
				removeSystemLocked(s.get());
			}

			else
				++i;
		}
	}

	void SkyrimPhysicsWorld::resetSystems()
	{
		std::lock_guard<decltype(m_lock)> l(m_lock);
		for (auto& i : m_systems)
			i->readTransform(i->prepareForRead(RESET_PHYSICS));
		WorldContactSampler::reset(m_systems);
		CapsuleColliders::instance().forgetMotion();
		GripService::instance().clear();
	}

	RE::BSEventNotifyControl SkyrimPhysicsWorld::ProcessEvent(const Events::FrameEvent* e, RE::BSTEventSource<Events::FrameEvent>*)
	{
		HDT_ZONE("hdtSMP64::FrameEvent");

		auto mm = RE::UI::GetSingleton();

		if ((e->gamePaused || mm->GameIsPaused()) && !m_suspended) {
			suspend();
		} else if (!(e->gamePaused || mm->GameIsPaused()) && m_suspended) {
			resume();
		}

		if (m_enableWind) {
			WeatherManager::runWeatherTick(RE::GetSecondsSinceLastFrame());
		}

		LARGE_INTEGER ticks;
		int64_t startTime = 0;
		int64_t endTime = 0;
		if (m_doMetrics) {
			QueryPerformanceCounter(&ticks);
			startTime = ticks.QuadPart;
		}

		// Wait here too: the game skips the frame sync while Alt+Tab is held, and with two steps queued a TBB
		// worker waiting inside the first can start the second and take m_lock twice.
		auto l = lockSimulation();

		float interval = (m_useRealTime ? RE::BSTimer::GetSingleton()->realTimeDelta : RE::BSTimer::GetSingleton()->delta);
		float steppedInterval = 0.0f;

		if (interval > FLT_EPSILON && !m_suspended && !m_systems.empty()) {
			doUpdate(interval);
			steppedInterval = interval;
		} else {
			CapsuleColliders::instance().forgetMotion();
			if (m_suspended && !m_loading) {
				writeTransform();
			}
		}

		if (m_doMetrics) {
			QueryPerformanceCounter(&ticks);
			endTime = ticks.QuadPart;
			QueryPerformanceFrequency(&ticks);
			// float ticks_per_ms = static_cast<float>(ticks.QuadPart) * 1e-3;
			m_SMPProcessingTimeInMainLoop = (endTime - startTime) / static_cast<float>(ticks.QuadPart) * 1e3f;
		}

		l.unlock();
		g_pluginInterface.onFrame({ m_suspended.load(), steppedInterval });

		return RE::BSEventNotifyControl::kContinue;
	}

	RE::BSEventNotifyControl SkyrimPhysicsWorld::ProcessEvent(const Events::FrameSyncEvent*, RE::BSTEventSource<Events::FrameSyncEvent>*)
	{
		const auto applyStep = [this] {
			std::lock_guard<decltype(m_lock)> l(m_lock);
			if (m_pendingTransformUpdate) {
				g_pluginInterface.onBeforeWrite();
				writeTransform();
				m_pendingTransformUpdate = false;
			}
			g_pluginInterface.updatePluginSystems();
		};

		if (m_doMetrics) {
			LARGE_INTEGER ticks, freq;
			QueryPerformanceCounter(&ticks);
			int64_t t0 = ticks.QuadPart;

			m_tasks.wait();

			QueryPerformanceCounter(&ticks);
			int64_t t1 = ticks.QuadPart;

			applyStep();

			QueryPerformanceCounter(&ticks);
			int64_t t2 = ticks.QuadPart;
			QueryPerformanceFrequency(&freq);
			float f = static_cast<float>(freq.QuadPart);

			float instWaitTime = (t1 - t0) / f * 1000.0f;
			float instWriteTime = (t2 - t1) / f * 1000.0f;
			float instSetupTime = m_SMPProcessingTimeInMainLoop;

			float instFpsImpact = instSetupTime + instWaitTime + instWriteTime;

			m_averageSMPProcessingTimeInMainLoop = (m_averageSMPProcessingTimeInMainLoop * (m_sampleSize - 1) + instFpsImpact) / m_sampleSize;

			// Smooth the individual components for logging so the math adds up perfectly visually. Kept in
			// members (not function-local static variables) so the in-game Perf tab / overlay can read the live breakdown.
			float& avgSetupTime = m_avgSetupMs;
			float& avgWaitTime = m_avgWaitMs;
			float& avgWriteTime = m_avgWriteMs;

			avgSetupTime = (avgSetupTime * (m_sampleSize - 1) + instSetupTime) / m_sampleSize;
			avgWaitTime = (avgWaitTime * (m_sampleSize - 1) + instWaitTime) / m_sampleSize;
			avgWriteTime = (avgWriteTime * (m_sampleSize - 1) + instWriteTime) / m_sampleSize;

			// The background thread's math time (this is already smoothed in doUpdate2ndStep)
			float avgBackgroundCalcTime = m_2ndStepAverageProcessingTime;

			// How much of that background math was successfully hidden?
			float avgHiddenTime = std::max(0.0f, avgBackgroundCalcTime - avgWaitTime);

			float avgTotalCpuWork = avgSetupTime + avgBackgroundCalcTime + avgWriteTime;

			logger::info(
				"[SMP Metrics] Avg Frame-time Impact: {:.2f}ms (Setup: {:.2f}, Wait: {:.2f}, Apply: {:.2f}) | Avg Hidden Time: {:.2f}ms | Avg Total CPU Work: {:.2f}ms",
				m_averageSMPProcessingTimeInMainLoop,  // This will exactly equal Setup + Wait + Apply
				avgSetupTime,
				avgWaitTime,
				avgWriteTime,
				avgHiddenTime,
				avgTotalCpuWork);
		} else {
			m_tasks.wait();
			applyStep();
		}

		g_pluginInterface.onFrameSync();

		return RE::BSEventNotifyControl::kContinue;
	}

	RE::BSEventNotifyControl SkyrimPhysicsWorld::ProcessEvent(const Events::ShutdownEvent*, RE::BSTEventSource<Events::ShutdownEvent>*)
	{
		const auto lock = lockSimulation();
		while (!m_systems.empty()) {
			const auto system = m_systems.back();
			removeSystemLocked(system.get());
		}

		return RE::BSEventNotifyControl::kContinue;
	}

	RE::BSEventNotifyControl SkyrimPhysicsWorld::ProcessEvent(const SKSE::CameraEvent* evn, RE::BSTEventSource<SKSE::CameraEvent>*)
	{
		if (evn && evn->oldState && evn->newState) {
			if (evn->oldState->id == RE::CameraState::kFirstPerson && evn->newState->id == RE::CameraState::kThirdPerson) {
				m_resetPc = 3;
			}
		}

		return RE::BSEventNotifyControl::kContinue;
	}
}
