#include "PluginInterfaceImpl.h"
#include "ActorManager.h"
#include "ExternalOwner.h"
#include "PluginGrip.h"
#include "PluginSystem.h"
#include "dhdtPapyrusFunctions.h"
#include "hdtCapsuleCollider.h"
#include "hdtDefaultBBP.h"
#include "hdtSkyrimPhysicsWorld.h"

#include <intrin.h>

hdt::PluginInterfaceImpl hdt::g_pluginInterface;

void hdt::PluginInterfaceImpl::addListener(IPreStepListener* l)
{
	if (l) {
		m_preStepDispatcher.AddEventSink(l);
	}
}

void hdt::PluginInterfaceImpl::removeListener(IPreStepListener* l)
{
	if (l) {
		m_preStepDispatcher.RemoveEventSink(l);
	}
}

void hdt::PluginInterfaceImpl::addListener(IPostStepListener* l)
{
	if (l) {
		m_postStepDispatcher.AddEventSink(l);
	}
}

void hdt::PluginInterfaceImpl::removeListener(IPostStepListener* l)
{
	if (l) {
		m_postStepDispatcher.RemoveEventSink(l);
	}
}

void hdt::PluginInterfaceImpl::addMeshOwner(IMeshOwner* owner, const MeshOwnerInfo& info)
{
	ExternalOwnerRegistry::instance().addOwner(owner, info);
}

void hdt::PluginInterfaceImpl::removeMeshOwner(IMeshOwner* owner)
{
	const auto serializeWithClaims = ActorManager::instance()->lockGuard();
	for (const std::uint32_t formId : ExternalOwnerRegistry::instance().removeOwner(owner)) {
		SKSE::GetTaskInterface()->AddTask([formId] {
			if (auto* actor = RE::TESForm::LookupByID<RE::Actor>(formId)) {
				papyrus::impl::ResetPhysicsImpl(actor, false);
			}
		});
	}
}

void hdt::PluginInterfaceImpl::reloadActorPhysics(RE::Actor* actor)
{
	if (!actor) {
		return;
	}

	SKSE::GetTaskInterface()->AddTask([handle = RE::ActorHandle(actor)] {
		if (auto a = handle.get()) {
			papyrus::impl::ResetPhysicsImpl(a.get(), false);
		}
	});
}

void hdt::PluginInterfaceImpl::addFrameListener(IFrameListener* l)
{
	m_frameDispatcher.AddEventSink(l);
}

void hdt::PluginInterfaceImpl::removeFrameListener(IFrameListener* l)
{
	m_frameDispatcher.RemoveEventSink(l);
}

void hdt::PluginInterfaceImpl::addFrameSyncListener(IFrameSyncListener* l)
{
	m_frameSyncDispatcher.AddEventSink(l);
}

void hdt::PluginInterfaceImpl::removeFrameSyncListener(IFrameSyncListener* l)
{
	m_frameSyncDispatcher.RemoveEventSink(l);
}

void hdt::PluginInterfaceImpl::addShutdownListener(IShutdownListener* l)
{
	m_shutdownDispatcher.AddEventSink(l);
}

void hdt::PluginInterfaceImpl::removeShutdownListener(IShutdownListener* l)
{
	m_shutdownDispatcher.RemoveEventSink(l);
}

namespace
{
	// A tail call from the caller makes this name the caller's caller (for example SKSE), so it is for the log only.
	std::string moduleNameAt(const void* address)
	{
		HMODULE module = nullptr;
		wchar_t path[MAX_PATH]{};
		if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
				static_cast<LPCWSTR>(address), &module) ||
			!GetModuleFileNameW(module, path, MAX_PATH)) {
			return "an unknown module";
		}
		std::wstring_view name(path);
		name.remove_prefix(name.find_last_of(L"\\/") + 1);
		return SKSE::stl::utf16_to_utf8(name).value_or("an unknown module");
	}
}

void hdt::PluginInterfaceImpl::setPlayerBodyCameraDriven(bool active)
{
	if (m_playerBodyCameraDriven.exchange(active) != active) {
		logger::info("{} {} the player's camera-driven body", moduleNameAt(_ReturnAddress()),
			active ? "engaged" : "released");
	}
}

bool hdt::PluginInterfaceImpl::isPlayerBodyCameraDriven() const
{
	return m_playerBodyCameraDriven.load();
}

void hdt::PluginInterfaceImpl::onPostPostLoad()
{
	// Send ourselves to any plugin that registered during the PostLoad event
	if (m_skseMessagingInterface) {
		m_skseMessagingInterface->Dispatch(PluginInterface::MSG_STARTUP, static_cast<PluginInterface*>(this), 0, nullptr);
	}
}

void hdt::PluginInterfaceImpl::init(const SKSE::LoadInterface* skse)
{
	//We need to have our SKSE plugin handle and the messaging interface in order to reach our plugins later
	if (skse) {
		m_sksePluginHandle = skse->GetPluginHandle();
		m_skseMessagingInterface = reinterpret_cast<SKSE::MessagingInterface*>(skse->QueryInterface(SKSE::LoadInterface::kMessaging));
	}
	if (!m_skseMessagingInterface) {
		logger::warn("Failed to get a messaging interface. Plugins will not work.");
	}
}

hdt::IGripService* hdt::PluginInterfaceImpl::getGripService()
{
	return &GripService::instance();
}

bool hdt::PluginInterfaceImpl::isLoading() const
{
	return SkyrimPhysicsWorld::get()->isLoading();
}

void hdt::PluginInterfaceImpl::addBeforeWriteListener(IBeforeWriteListener* l)
{
	if (l) {
		m_beforeWriteDispatcher.AddEventSink(l);
	}
}

void hdt::PluginInterfaceImpl::removeBeforeWriteListener(IBeforeWriteListener* l)
{
	if (l) {
		m_beforeWriteDispatcher.RemoveEventSink(l);
	}
}

hdt::IPluginSystem* hdt::PluginInterfaceImpl::createSystem(RE::NiNode* root, const SystemOptions& options)
{
	constexpr std::size_t kMaxPluginSystems = 256;
	{
		std::lock_guard l(m_systemsMutex);
		if (m_pluginSystems.size() >= kMaxPluginSystems) {
			logger::warn("createSystem refused: {} plugin systems already exist", m_pluginSystems.size());
			return nullptr;
		}
	}
	auto* system = createPluginSystem(root, options);
	if (system) {
		std::lock_guard l(m_systemsMutex);
		m_pluginSystems.push_back(system);
	}
	return system;
}

std::uint32_t hdt::PluginInterfaceImpl::addCapsuleCollider(const CapsuleColliderDesc& desc)
{
	return CapsuleColliders::instance().add(desc);
}

void hdt::PluginInterfaceImpl::setCapsuleCollider(std::uint32_t handle, const Vec3& a, const Vec3& b, float radius)
{
	CapsuleColliders::instance().set(handle, a, b, radius);
}

void hdt::PluginInterfaceImpl::removeCapsuleCollider(std::uint32_t handle)
{
	CapsuleColliders::instance().remove(handle);
}

void hdt::PluginInterfaceImpl::forgetPluginSystem(IPluginSystem* system)
{
	std::lock_guard l(m_systemsMutex);
	std::erase(m_pluginSystems, system);
}

void hdt::PluginInterfaceImpl::destroyPluginSystems()
{
	std::vector<IPluginSystem*> left;
	{
		std::lock_guard l(m_systemsMutex);
		left = m_pluginSystems;
	}
	for (auto* system : left) {
		system->destroy();
	}
	CapsuleColliders::instance().clear();
}

void hdt::PluginInterfaceImpl::updatePluginSystems()
{
	std::vector<PluginSystem*> systems;
	{
		std::lock_guard l(m_systemsMutex);
		systems.reserve(m_pluginSystems.size());
		for (auto* system : m_pluginSystems) {
			systems.push_back(static_cast<PluginSystem*>(system));
		}
	}
	// One system a frame, in turn: redrawing a torn mesh is slow, and a swing can tear several banners at once.
	for (std::size_t i = 0; i < systems.size(); ++i) {
		const std::size_t at = (m_nextSeparation + i) % systems.size();
		if (systems[at]->updateSeparation()) {
			m_nextSeparation = at + 1;
			break;
		}
	}
	meshsep::releaseRetiredMeshes();
}
