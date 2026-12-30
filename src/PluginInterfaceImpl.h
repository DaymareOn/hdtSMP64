#pragma once

#include "PluginAPI.h"

#include <atomic>
#include <mutex>
#include <vector>

namespace hdt
{
	class PluginInterfaceImpl final : public PluginInterface
	{
	public:
		PluginInterfaceImpl() = default;
		~PluginInterfaceImpl() = default;

		PluginInterfaceImpl(const PluginInterfaceImpl&) = delete;
		PluginInterfaceImpl& operator=(const PluginInterfaceImpl&) = delete;

		virtual const VersionInfo& getVersionInfo() const { return m_versionInfo; }

		virtual void addListener(IPreStepListener* l) override;
		virtual void removeListener(IPreStepListener* l) override;

		virtual void addListener(IPostStepListener* l) override;
		virtual void removeListener(IPostStepListener* l) override;

		virtual void addMeshOwner(IMeshOwner* owner, const MeshOwnerInfo& info) override;
		virtual void removeMeshOwner(IMeshOwner* owner) override;

		virtual void reloadActorPhysics(RE::Actor* actor) override;

		virtual void addFrameListener(IFrameListener* l) override;
		virtual void removeFrameListener(IFrameListener* l) override;

		virtual void addFrameSyncListener(IFrameSyncListener* l) override;
		virtual void removeFrameSyncListener(IFrameSyncListener* l) override;

		virtual void addShutdownListener(IShutdownListener* l) override;
		virtual void removeShutdownListener(IShutdownListener* l) override;

		virtual void setPlayerBodyCameraDriven(bool active) override;
		virtual bool isPlayerBodyCameraDriven() const override;

		virtual IGripService* getGripService() override;

		virtual std::uint32_t getXmlSchemaVersion() const override { return 4; }
		virtual bool isLoading() const override;
		virtual void addBeforeWriteListener(IBeforeWriteListener* l) override;
		virtual void removeBeforeWriteListener(IBeforeWriteListener* l) override;
		virtual IPluginSystem* createSystem(RE::NiNode* root, const SystemOptions& options) override;
		virtual std::uint32_t addCapsuleCollider(const CapsuleColliderDesc& desc) override;
		virtual void setCapsuleCollider(std::uint32_t handle, const Vec3& a, const Vec3& b, float radius) override;
		virtual void removeCapsuleCollider(std::uint32_t handle) override;

		bool simulationRequested() const { return m_simulatedSystems.load(std::memory_order_relaxed) > 0; }
		void countSimulatedSystem(int delta) { m_simulatedSystems.fetch_add(delta, std::memory_order_relaxed); }
		void destroyPluginSystems();
		void forgetPluginSystem(IPluginSystem* system);
		// @brief Redraws one torn system and frees replaced meshes. Call every frame, stepped or not, under the simulation lock.
		void updatePluginSystems();

		void onPostPostLoad();

		void onPreStep(const PreStepEvent& e) { sendStepEvent(m_preStepDispatcher, e); }
		void onFrame(const PluginFrameEvent& e) { m_frameDispatcher.SendEvent(std::addressof(e)); }
		void onFrameSync()
		{
			const PluginFrameSyncEvent e;
			m_frameSyncDispatcher.SendEvent(std::addressof(e));
		}
		void onBeforeWrite()
		{
			const PluginBeforeWriteEvent e;
			m_beforeWriteDispatcher.SendEvent(std::addressof(e));
		}
		void onShutdown()
		{
			const PluginShutdownEvent e;
			m_shutdownDispatcher.SendEvent(std::addressof(e));
		}
		void onPostStep(const PostStepEvent& e) { sendStepEvent(m_postStepDispatcher, e); }

		void init(const SKSE::LoadInterface* skse);

	private:
		// @brief SendEvent that lets listeners still be added after one of them throws.
		template <class Event>
		static void sendStepEvent(RE::BSTEventSource<Event>& dispatcher, const Event& e)
		{
			try {
				dispatcher.SendEvent(std::addressof(e));
			} catch (...) {
				RE::BSSpinLockGuard locker(dispatcher.lock);
				dispatcher.notifying = false;
				throw;
			}
		}

		VersionInfo m_versionInfo{ INTERFACE_VERSION, BULLET_VERSION };
		RE::BSTEventSource<PreStepEvent> m_preStepDispatcher;
		RE::BSTEventSource<PostStepEvent> m_postStepDispatcher;
		RE::BSTEventSource<PluginFrameEvent> m_frameDispatcher;
		RE::BSTEventSource<PluginFrameSyncEvent> m_frameSyncDispatcher;
		RE::BSTEventSource<PluginShutdownEvent> m_shutdownDispatcher;
		RE::BSTEventSource<PluginBeforeWriteEvent> m_beforeWriteDispatcher;

		std::mutex m_systemsMutex;
		std::vector<IPluginSystem*> m_pluginSystems;
		std::size_t m_nextSeparation = 0;
		std::atomic<int> m_simulatedSystems{ 0 };

		std::atomic<bool> m_playerBodyCameraDriven{ false };

		SKSE::PluginHandle m_sksePluginHandle;
		SKSE::MessagingInterface* m_skseMessagingInterface;
	};

	extern PluginInterfaceImpl g_pluginInterface;
}
