#pragma once

#include "DynamicHDT.h"
#include "dhdtTranslationLockRegistry.h"
#include <hdtSerialization.h>

#include <mutex>
#include <vector>

extern bool g_hasPapyrusExtension;

namespace hdt
{
	namespace Override
	{

		//The formID of the armoraddon in ArmorAttachEvent cannot be acquired, which makes it impossible to check override by the formID upon attaching armoraddon.
		class OverrideManager :
			public Serializer<void>,
			public RE::BSTEventSink<RE::TESFormDeleteEvent>
		{
		public:
			~OverrideManager() {};

			//Override virtual methods inherited from Serializer
			uint32_t FormatVersion() override { return 1; };

			uint32_t StorageName() override { return 'APFW'; };

			std::stringstream Serialize() override;

			/// Applies the state read from a side file on top of DynamicHDT's current state; the caller empties the
			/// current state first with clearState. The file's translation locks are recorded before its physics files
			/// are swapped, so the bodies the swaps rebuild already get their locks. Does nothing when DynamicHDT's
			/// script is not installed.
			void Deserialize(std::stringstream&) override;
			//Inherit End

			static OverrideManager* GetSingleton();

			/// True when DynamicHDT's script (Data/Scripts/DynamicHDT.pex) is installed, checked on each call: only then
			/// can scripts set DynamicHDT's state, and only then is it saved and loaded.
			bool isActive();

			/// Forgets all of DynamicHDT's state: a new game, or a game being loaded, starts from none and gets only what
			/// its own side file holds. Call it under the ActorManager mutex, like every change to that state.
			void clearState();

			std::string queryOverrideData();

			bool registerOverride(uint32_t actor_formID, std::string old_file_path, std::string new_file_path);

			std::string checkOverride(uint32_t actor_formID, std::string old_file_path);

			/// The translation locks scripts asked for with LockTranslation, kept until they unlock them, after the locks
			/// of the actors deleted since the last call were removed. Use it under the ActorManager mutex.
			dhdt::TranslationLockRegistry& translationLocks();

			/// Whether a deleted actor loses its translation locks (ProcessEvent). Switched off from kPreLoadGame to
			/// kPostLoadGame: the game may delete the previous session's temporary actors while it loads, and their form
			/// IDs can be the ones the loaded save's locks belong to. Switching it off also forgets the deletions not yet
			/// applied, which belong to the game being left.
			void setDeleteEventsHandled(bool handled);

			/// A deleted actor loses its translation locks: the game reuses the form ID of a deleted temporary actor, and
			/// its lock would otherwise pin a bone of the next actor to get that ID. Only notes the form ID: the event
			/// comes on whichever game thread deletes the form, maybe holding game locks that a thread holding the
			/// ActorManager mutex waits for, so the registry drops the actor at its next use (translationLocks).
			RE::BSEventNotifyControl ProcessEvent(const RE::TESFormDeleteEvent* a_event,
				RE::BSTEventSource<RE::TESFormDeleteEvent>* a_source) override;

		protected:
			OverrideManager() = default;
			std::unordered_map<uint32_t, std::unordered_map<std::string, std::string>> m_ActorPhysicsFileSwapList;
			dhdt::TranslationLockRegistry m_translationLocks;
			// Deleted form IDs not yet removed from m_translationLocks, and whether deletions are noted at all. Guarded by
			// their own mutex, never held while taking another one.
			std::mutex m_deletedFormsLock;
			std::vector<uint32_t> m_deletedForms;
			bool m_handleDeleteEvents = true;
		};
	}
}
