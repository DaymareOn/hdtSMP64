#pragma once

// The translation locks scripts have asked for with DynamicHDT.LockTranslation, kept apart from the physics bodies they
// act on: a lock is a request on (actor, bone name) that lives from the call until the script unlocks it, while the
// bodies are rebuilt at every armor change, reset or physics-file swap. ActorManager re-applies these requests to each
// rebuilt body; DynamicHDT's side file saves them with the game. Game-independent, so it is tested headlessly
// (tests/validator/test_translation_lock_registry.cpp).

#include "hdtBoneTranslationLock.h"
#include "hdtStringUtils.h"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace hdt::dhdt
{
	/// The longest bone name a script may lock, in bytes.
	constexpr size_t kMaxBoneNameLength = 256;

	/// True for a bone name a script may lock: not empty, at most kMaxBoneNameLength bytes, no control character (the
	/// side file stores one name per line, tab-separated, so a tab or a line break would corrupt it).
	inline bool isValidBoneName(std::string_view name)
	{
		if (name.empty() || name.size() > kMaxBoneNameLength)
			return false;
		for (const unsigned char c : name) {
			if (c < 32 || c == 127)
				return false;
		}
		return true;
	}

	/// The name a lock on `boneName` is kept under: lower-case, as the engine compares names without case, and without
	/// the prefix FSMP's rename puts before a bone only an item's mesh brings (StripPhysicsAutoRenamePrefix). That
	/// prefix holds the item's place among the actor's worn items, which changes when the items are put on in another
	/// order, while the lock must stay.
	inline std::string lockKey(std::string_view boneName)
	{
		return ToLowerAscii(std::string(StripPhysicsAutoRenamePrefix(boneName)));
	}

	/// Per actor form ID, per bone name, the axes a script locked. Bone names compare by lockKey and are stored as it
	/// gives them. Only locks with at least one axis are kept: setting no axis removes the lock. Not thread-safe:
	/// OverrideManager owns it and every access holds the ActorManager mutex.
	class TranslationLockRegistry
	{
	public:
		/// Records the lock `axes` on (actor, bone), replacing any earlier one; no axis removes it.
		void set(uint32_t actorFormID, std::string_view boneName, TranslationLockAxes axes)
		{
			const std::string key = lockKey(boneName);
			if (axes.any()) {
				m_locks[actorFormID][key] = axes;
				return;
			}

			const auto actor = m_locks.find(actorFormID);
			if (actor == m_locks.end())
				return;
			actor->second.erase(key);
			if (actor->second.empty())
				m_locks.erase(actor);
		}

		/// The lock on (actor, bone), if any.
		std::optional<TranslationLockAxes> find(uint32_t actorFormID, std::string_view boneName) const
		{
			const auto actor = m_locks.find(actorFormID);
			if (actor == m_locks.end())
				return std::nullopt;
			const auto bone = actor->second.find(lockKey(boneName));
			if (bone == actor->second.end())
				return std::nullopt;
			return bone->second;
		}

		/// Removes every lock of an actor (the actor was deleted, and the game may reuse its form ID).
		void eraseActor(uint32_t actorFormID) { m_locks.erase(actorFormID); }

		void clear() { m_locks.clear(); }
		bool empty() const { return m_locks.empty(); }

		/// Calls `visit(actorFormID, boneName, axes)` for every lock, by increasing form ID then bone name, so a file
		/// written from it is the same for the same locks.
		template <class Visit>
		void forEach(Visit&& visit) const
		{
			for (const auto& [actorFormID, bones] : m_locks) {
				for (const auto& [boneName, axes] : bones)
					visit(actorFormID, boneName, axes);
			}
		}

	private:
		std::map<uint32_t, std::map<std::string, TranslationLockAxes>> m_locks;
	};
}
