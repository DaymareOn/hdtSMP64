// TranslationLockRegistry tests: the DynamicHDT.LockTranslation requests that outlive the physics bodies they act on.
// A lock lives on (actor, bone name) from the call until the script unlocks it.

#include "dhdtTranslationLockRegistry.h"

#include <doctest/doctest.h>

#include <string>
#include <tuple>
#include <vector>

namespace
{
	using Axes = hdt::TranslationLockAxes;

	constexpr uint32_t kPlayer = 0x00000014;
	constexpr uint32_t kSpawnedNpc = 0xFF000801;

	std::vector<std::tuple<uint32_t, std::string, Axes>> contents(const hdt::dhdt::TranslationLockRegistry& registry)
	{
		std::vector<std::tuple<uint32_t, std::string, Axes>> locks;
		registry.forEach([&](uint32_t actor, const std::string& bone, Axes axes) { locks.emplace_back(actor, bone, axes); });
		return locks;
	}
}

TEST_CASE("a lock is found on its actor and bone until it is unlocked")
{
	hdt::dhdt::TranslationLockRegistry registry;
	CHECK(registry.empty());

	registry.set(kPlayer, "NPC L Breast", { true, false, true });
	CHECK_FALSE(registry.empty());
	CHECK(registry.find(kPlayer, "NPC L Breast") == Axes{ true, false, true });
	CHECK_FALSE(registry.find(kPlayer, "NPC R Breast").has_value());
	CHECK_FALSE(registry.find(kSpawnedNpc, "NPC L Breast").has_value());

	registry.set(kPlayer, "NPC L Breast", {});  // all three flags false: unlock
	CHECK_FALSE(registry.find(kPlayer, "NPC L Breast").has_value());
	CHECK(registry.empty());
}

TEST_CASE("bone names match without case, as the engine's names do")
{
	hdt::dhdt::TranslationLockRegistry registry;
	registry.set(kPlayer, "NPC L Breast", { true, true, true });
	CHECK(registry.find(kPlayer, "npc l breast").has_value());
	CHECK(registry.find(kPlayer, "NPC L BREAST").has_value());

	registry.set(kPlayer, "npc l BREAST", {});
	CHECK(registry.empty());
}

TEST_CASE("a new lock on the same bone replaces the axes, and two actors keep their own locks")
{
	hdt::dhdt::TranslationLockRegistry registry;
	registry.set(kPlayer, "Hair", { true, false, false });
	registry.set(kSpawnedNpc, "Hair", { false, false, true });
	registry.set(kPlayer, "Hair", { false, true, false });

	CHECK(registry.find(kPlayer, "Hair") == Axes{ false, true, false });
	CHECK(registry.find(kSpawnedNpc, "Hair") == Axes{ false, false, true });

	registry.set(kPlayer, "Hair", {});
	CHECK(registry.find(kSpawnedNpc, "Hair") == Axes{ false, false, true });
}

TEST_CASE("unlocking a bone that has no lock changes nothing")
{
	hdt::dhdt::TranslationLockRegistry registry;
	registry.set(kPlayer, "Hair", {});
	CHECK(registry.empty());

	registry.set(kPlayer, "Tail", { true, true, true });
	registry.set(kPlayer, "Hair", {});
	registry.set(kSpawnedNpc, "Hair", {});
	CHECK(contents(registry) == std::vector<std::tuple<uint32_t, std::string, Axes>>{ { kPlayer, "tail", { true, true, true } } });
}

TEST_CASE("a deleted actor loses all its locks and no other actor's")
{
	hdt::dhdt::TranslationLockRegistry registry;
	registry.set(kSpawnedNpc, "Hair", { true, true, true });
	registry.set(kSpawnedNpc, "Tail", { true, false, false });
	registry.set(kPlayer, "Hair", { false, true, false });

	registry.eraseActor(kSpawnedNpc);
	CHECK(contents(registry) == std::vector<std::tuple<uint32_t, std::string, Axes>>{ { kPlayer, "hair", { false, true, false } } });

	registry.clear();
	CHECK(registry.empty());
}

TEST_CASE("forEach lists every lock by form ID then bone name")
{
	hdt::dhdt::TranslationLockRegistry registry;
	registry.set(kSpawnedNpc, "b", { true, false, false });
	registry.set(kPlayer, "Z", { false, true, false });
	registry.set(kPlayer, "a", { false, false, true });

	CHECK(contents(registry) == std::vector<std::tuple<uint32_t, std::string, Axes>>{
									{ kPlayer, "a", { false, false, true } },
									{ kPlayer, "z", { false, true, false } },
									{ kSpawnedNpc, "b", { true, false, false } },
								});
}

TEST_CASE("a script may lock only a bone name that fits on one line of the side file")
{
	CHECK(hdt::dhdt::isValidBoneName("NPC L Breast"));
	CHECK(hdt::dhdt::isValidBoneName("Été"));
	CHECK(hdt::dhdt::isValidBoneName(std::string(256, 'a')));

	CHECK_FALSE(hdt::dhdt::isValidBoneName(""));
	CHECK_FALSE(hdt::dhdt::isValidBoneName(std::string(257, 'a')));
	for (const char* name : { "tab\tname", "line\nbreak", "carriage\rreturn", "unit\x1F", "start\x01", "del\x7F" }) {
		CAPTURE(name);
		CHECK_FALSE(hdt::dhdt::isValidBoneName(name));
	}
}
