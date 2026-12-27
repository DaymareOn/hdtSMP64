#pragma once

#include "DynamicHDT.h"

namespace hdt
{
	namespace papyrus
	{
		bool RegisterAllFunctions(const SKSE::PapyrusInterface* a_papy_intfc);

		bool ReloadPhysicsFile(RE::StaticFunctionTag* base, RE::Actor* on_actor, RE::TESObjectARMA* on_item, RE::BSFixedString physics_file_path, bool persist, bool verbose_log);

		bool SwapPhysicsFile(RE::StaticFunctionTag* base, RE::Actor* on_actor, RE::BSFixedString old_physics_file_path, RE::BSFixedString new_physics_file_path, bool persist, bool verbose_log);

		RE::BSFixedString QueryCurrentPhysicsFile(RE::StaticFunctionTag* base, RE::Actor* on_actor, RE::TESObjectARMA* on_item, bool verbose_log);

		// Toggle bones between kinematic and dynamic
		// Returns array of bools, each entry is the PREVIOUS state of that bone index:
		// - true  = bone was dynamic (physics was ON)
		// - false = bone was kinematic (physics was OFF / not found)
		std::vector<bool> TogglePhysics(RE::StaticFunctionTag* base, RE::Actor* actor, std::vector<RE::BSFixedString> boneNames, bool on);

		// Lock/unlock a bone's translation on individual world axes while leaving its rotation (jiggle)
		// under physics. Each of lockX/lockY/lockZ freezes that world axis (Bullet linear factor -> 0);
		// passing false restores normal translation on that axis. Saved with the game, and unlike TogglePhysics
		// the bone stays a dynamic, rotating body instead of becoming kinematic.
		// Returns a Bool array parallel to boneNames: entry i = whether the actor carries that bone now (the lock is kept either way).
		std::vector<bool> LockTranslation(RE::StaticFunctionTag* base, RE::Actor* actor, std::vector<RE::BSFixedString> boneNames, bool lockX, bool lockY, bool lockZ);

		// Reset an actor's SMP physics systems
		// - full = true  -> complete reset, bones snap to reference pose
		// - full = false -> soft reset, current bone poses are preserved
		void ResetPhysics(RE::StaticFunctionTag* base, RE::Actor* actor, bool full);

		namespace impl
		{
			bool ReloadPhysicsFileImpl(uint32_t on_actor_formID, uint32_t on_item_formID, std::string physics_file_path, bool persist, bool verbose_log);

			bool SwapPhysicsFileImpl(uint32_t on_actor_formID, std::string old_physics_file_path, std::string new_physics_file_path, bool persist, bool verbose_log);

			std::string QueryCurrentPhysicsFileImpl(uint32_t on_actor_formID, uint32_t on_item_formID, bool verbose_log);

			std::vector<bool> TogglePhysicsImpl(RE::Actor* actor, std::vector<RE::BSFixedString>& boneNames, bool on);

			std::vector<bool> LockTranslationImpl(RE::Actor* actor, std::vector<RE::BSFixedString>& boneNames, bool lockX, bool lockY, bool lockZ);

			void ResetPhysicsImpl(RE::Actor* actor, bool full);
		}

		// uint32_t FindOrCreateAnonymousSystem(RE::StaticFunctionTag* base, RE::TESObjectARMA* system_model, bool verbose_log);

		// uint32_t AttachAnonymousSystem(RE::StaticFunctionTag* base, RE::Actor* on_actor, uint32_t system_handle, bool verbose_log);

		// uint32_t DetachAnonymousSystem(RE::StaticFunctionTag* base, RE::Actor* on_actor, uint32_t system_handle, bool verbose_log);
	}
}
