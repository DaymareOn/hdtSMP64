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

TEST_CASE("a bone only an item's mesh brings matches by its XML name, whatever number FSMP's rename gives it")
{
	// FSMP renames such a bone "hdtSSEPhysics_AutoRename_<Armor|Head>_<number> <XML name>", where the number is the
	// item's place among the actor's worn items: putting the items on in another order changes it, so the lock must
	// not depend on that number.
	hdt::dhdt::TranslationLockRegistry registry;
	registry.set(kPlayer, "Ash_B1 3", { true, true, false });
	CHECK(registry.find(kPlayer, "hdtSSEPhysics_AutoRename_Armor_00000005 Ash_B1 3") == Axes{ true, true, false });
	CHECK(registry.find(kPlayer, "HDTSSEPHYSICS_AUTORENAME_ARMOR_0000000A ash_b1 3") == Axes{ true, true, false });
	CHECK(registry.find(kPlayer, "hdtSSEPhysics_AutoRename_Head_00000002 Ash_B1 3") == Axes{ true, true, false });
	CHECK_FALSE(registry.find(kPlayer, "hdtSSEPhysics_AutoRename_Armor_00000005 Ash_B1 4").has_value());

	// A script that passes the renamed name locks the same bone, stored under its XML name.
	registry.set(kSpawnedNpc, "hdtSSEPhysics_AutoRename_Head_00000002 Kikyo Back 4", { true, false, false });
	CHECK(registry.find(kSpawnedNpc, "Kikyo Back 4") == Axes{ true, false, false });
	CHECK(registry.find(kSpawnedNpc, "hdtSSEPhysics_AutoRename_Head_00000003 Kikyo Back 4") == Axes{ true, false, false });
	CHECK(contents(registry) == std::vector<std::tuple<uint32_t, std::string, Axes>>{
									{ kPlayer, "ash_b1 3", { true, true, false } },
									{ kSpawnedNpc, "kikyo back 4", { true, false, false } },
								});

	registry.set(kPlayer, "hdtSSEPhysics_AutoRename_Armor_00000009 Ash_B1 3", {});
	CHECK_FALSE(registry.find(kPlayer, "Ash_B1 3").has_value());
}

TEST_CASE("only a leading rename prefix is taken off a bone name")
{
	CHECK(hdt::StripPhysicsAutoRenamePrefix("hdtSSEPhysics_AutoRename_Armor_00000005 Ash_B1 3") == "Ash_B1 3");
	CHECK(hdt::StripPhysicsAutoRenamePrefix("hdtsmp hdtSSEPhysics_AutoRename_Armor_00000005 Ash") ==
		  "hdtsmp hdtSSEPhysics_AutoRename_Armor_00000005 Ash");
	CHECK(hdt::StripPhysicsAutoRenamePrefix("NPC L Breast") == "NPC L Breast");
	CHECK(hdt::StripPhysicsAutoRenamePrefix("hdtSSEPhysics_AutoRename_NoSpace") == "hdtSSEPhysics_AutoRename_NoSpace");
	CHECK(hdt::StripPhysicsAutoRenamePrefix("hdtSSEPhysics_AutoRen") == "hdtSSEPhysics_AutoRen");
	CHECK(hdt::StripPhysicsAutoRenamePrefix("") == "");

	// Nothing after the prefix: the name is kept whole, so a lock never gets an empty name the side file cannot store.
	CHECK(hdt::StripPhysicsAutoRenamePrefix("hdtSSEPhysics_AutoRename_Armor_00000005 ") == "hdtSSEPhysics_AutoRename_Armor_00000005 ");
	hdt::dhdt::TranslationLockRegistry registry;
	registry.set(kPlayer, "hdtSSEPhysics_AutoRename_Armor_00000005 ", { true, true, true });
	CHECK(contents(registry) == std::vector<std::tuple<uint32_t, std::string, Axes>>{
									{ kPlayer, "hdtssephysics_autorename_armor_00000005 ", { true, true, true } } });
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
