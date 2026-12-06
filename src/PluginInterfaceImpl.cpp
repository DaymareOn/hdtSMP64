#include "PluginInterfaceImpl.h"
#include "ActorManager.h"
#include "ExternalOwner.h"
#include "dhdtPapyrusFunctions.h"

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
	HMODULE moduleAt(const void* address)
	{
		HMODULE module = nullptr;
		GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
			static_cast<LPCWSTR>(address), &module);
		return module;
	}

	std::string moduleName(HMODULE module)
	{
		wchar_t path[MAX_PATH]{};
		if (!module || !GetModuleFileNameW(module, path, MAX_PATH)) {
			return "an unknown module";
		}
		std::wstring_view name(path);
		name.remove_prefix(name.find_last_of(L"\\/") + 1);
		return SKSE::stl::utf16_to_utf8(name).value_or("an unknown module");
	}
}

void hdt::PluginInterfaceImpl::setPlayerBodyCameraDriven(bool active)
{
	const HMODULE caller = moduleAt(_ReturnAddress());
	if (m_cameraDriverModule && caller != m_cameraDriverModule) {
		logger::warn("Ignored setPlayerBodyCameraDriven({}) from {}: {} drives the player's body", active,
			moduleName(caller), moduleName(m_cameraDriverModule));
		return;
	}
	if (active != m_playerBodyCameraDriven.load()) {
		logger::info("{} {} the player's camera-driven body", moduleName(caller), active ? "engaged" : "released");
	}
	m_cameraDriverModule = active ? caller : nullptr;
	m_playerBodyCameraDriven.store(active);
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
