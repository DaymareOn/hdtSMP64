#include "dhdtOverrideManager.h"
#include "ActorManager.h"
#include "dhdtFile.h"
#include <dhdtPapyrusFunctions.h>

using namespace hdt::Override;

bool g_hasPapyrusExtension = false;

OverrideManager* hdt::Override::OverrideManager::GetSingleton()
{
	static OverrideManager g_overrideManager;
	return &g_overrideManager;
}

bool checkPapyrusExtension()
{
	// Opened for reading only: a script file the mod manager made read-only is still installed.
	std::ifstream ifs("Data/Scripts/DynamicHDT.pex", std::ios::in);
	if (!ifs || !ifs.is_open()) {
		g_hasPapyrusExtension = false;
		return false;
	}
	ifs.close();
	g_hasPapyrusExtension = true;
	return true;
}

bool hdt::Override::OverrideManager::isActive()
{
	return checkPapyrusExtension();
}

void hdt::Override::OverrideManager::clearState()
{
	m_ActorPhysicsFileSwapList.clear();
	m_translationLocks.clear();
}

hdt::dhdt::TranslationLockRegistry& hdt::Override::OverrideManager::translationLocks()
{
	std::vector<uint32_t> deleted;
	{
		std::lock_guard lock(m_deletedFormsLock);
		deleted.swap(m_deletedForms);
	}
	for (const auto formID : deleted)
		m_translationLocks.eraseActor(formID);
	return m_translationLocks;
}

void hdt::Override::OverrideManager::setDeleteEventsHandled(bool handled)
{
	std::lock_guard lock(m_deletedFormsLock);
	m_handleDeleteEvents = handled;
	if (!handled)
		m_deletedForms.clear();
}

RE::BSEventNotifyControl hdt::Override::OverrideManager::ProcessEvent(const RE::TESFormDeleteEvent* a_event,
	RE::BSTEventSource<RE::TESFormDeleteEvent>*)
{
	if (a_event) {
		std::lock_guard lock(m_deletedFormsLock);
		if (m_handleDeleteEvents)
			m_deletedForms.push_back(a_event->formID);
	}
	return RE::BSEventNotifyControl::kContinue;
}

std::string hdt::Override::OverrideManager::queryOverrideData()
{
	std::string console_print("[DynamicHDT] -- Querying existing override data...\n");

	for (auto i : m_ActorPhysicsFileSwapList) {
		console_print += "Actor formID: " + util::UInt32toString(i.first) + "\t" + std::to_string(i.second.size()) + "\n";
		for (auto j : i.second) {
			console_print += "\tOriginal file: " + j.first + "\n\t\t| Override: " + j.second + "\n";
		}
	}

	console_print += "[DynamicHDT] -- Query finished...\n";
	return console_print;
}

bool hdt::Override::OverrideManager::registerOverride(uint32_t actor_formID, std::string old_file_path, std::string new_file_path)
{
	if (old_file_path.empty())
		return false;
	for (auto& e : m_ActorPhysicsFileSwapList[actor_formID]) {
		if (e.second == old_file_path) {
			old_file_path = e.first;
		}
	}
	m_ActorPhysicsFileSwapList[actor_formID][old_file_path] = new_file_path;
	return true;
}

std::string hdt::Override::OverrideManager::checkOverride(uint32_t actor_formID, std::string old_file_path)
{
	auto iter1 = m_ActorPhysicsFileSwapList.find(actor_formID);
	if (iter1 != m_ActorPhysicsFileSwapList.end()) {
		auto iter2 = iter1->second.find(old_file_path);
		if (iter2 != iter1->second.end()) {
			return iter2->second;
		}
	}
	return std::string();
}

std::stringstream hdt::Override::OverrideManager::Serialize()
{
	std::stringstream data_stream;
	if (!checkPapyrusExtension())
		return data_stream;

	// A lock is not saved when its form ID now names a deleted form or something other than an actor, even if the delete
	// event was missed. A form ID that names nothing in memory is kept: an actor of an unloaded cell is still alive.
	const auto actorExists = [](uint32_t formID) {
		const auto form = RE::TESForm::LookupByID(formID);
		return !form || (!form->IsDeleted() && form->Is(RE::FormType::ActorCharacter));
	};
	data_stream << dhdt::formatOverrides(m_ActorPhysicsFileSwapList) << dhdt::formatTranslationLocks(translationLocks(), actorExists);
	return data_stream;
}

void hdt::Override::OverrideManager::Deserialize(std::stringstream& data_stream)
{
	if (!checkPapyrusExtension())
		return;

	const auto contents = dhdt::parseSideFile(data_stream);
	if (contents.unknownLocksVersion)
		logger::warn("[DynamicHDT] The save's translation locks are in a format this version does not read: none restored.");
	if (contents.droppedLockLines)
		logger::warn("[DynamicHDT] {} unreadable translation-lock lines of the save were skipped.", contents.droppedLockLines);
	for (const auto& lock : contents.locks)
		translationLocks().set(lock.actorFormID, lock.boneName, lock.axes);
	if (!contents.locks.empty())
		logger::info("[DynamicHDT] {} translation locks restored from the save.", contents.locks.size());

	try {
		for (const auto& entry : contents.overrides)
			hdt::papyrus::impl::SwapPhysicsFileImpl(entry.actorFormID, entry.originalFile, entry.overrideFile, true, false);
	} catch (std::exception& e) {
		RE::ConsoleLog::GetSingleton()->Print("[DynamicHDT] ERROR! -- Failed parsing override data.");
		RE::ConsoleLog::GetSingleton()->Print("[DynamicHDT] Error(): %s\nWhat():\n\t%s", typeid(e).name(), e.what());
	}
}
