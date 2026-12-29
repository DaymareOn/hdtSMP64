#include <doctest/doctest.h>

#include "PluginGripAPI.h"
#include "PluginSizedStruct.h"

#include <array>
#include <cstddef>

using namespace hdt;

namespace
{
	constexpr std::uint32_t kOlderState = offsetof(StrandHoldState, slipped);
	constexpr std::uint32_t kOlderHold = offsetof(StrandHold, stiffness);

	StrandHoldState filledState()
	{
		StrandHoldState state;
		state.handle = 7;
		state.tension = 1.5f;
		state.pulled = 0.5f;
		state.slipped = true;
		state.heldWorld = { 1, 2, 3 };
		return state;
	}
}

TEST_CASE("a caller with the same header gets every field")
{
	StrandHoldState caller;
	CHECK(writeSized(filledState(), caller));
	CHECK(caller.handle == 7);
	CHECK(caller.slipped);
	CHECK(caller.heldWorld.z == 3.0f);
}

TEST_CASE("nothing is written past an older caller's struct")
{
	StrandHoldState caller;
	caller.size = kOlderState;
	CHECK(writeSized(filledState(), caller));
	CHECK(caller.size == kOlderState);
	CHECK(caller.handle == 7);
	CHECK(caller.pulled == 0.5f);
	CHECK_FALSE(caller.slipped);
	CHECK(caller.heldWorld.x == 0.0f);
}

TEST_CASE("a newer caller's extra fields are left alone")
{
	struct Newer
	{
		StrandHoldState known;
		std::uint32_t added = 42;
	};
	Newer caller;
	caller.known.size = sizeof(Newer);
	CHECK(writeSized(filledState(), caller.known));
	CHECK(caller.known.size == sizeof(Newer));
	CHECK(caller.known.heldWorld.z == 3.0f);
	CHECK(caller.added == 42);
}

TEST_CASE("fields an older caller does not have keep their defaults")
{
	StrandHold caller;
	caller.size = kOlderHold;
	caller.system = 9;
	caller.stiffness = 123.0f;
	StrandHold own;
	CHECK(readSized(caller, own));
	CHECK(own.size == sizeof(StrandHold));
	CHECK(own.system == 9);
	CHECK(own.stiffness == 0.0f);
}

TEST_CASE("a struct without a usable size is refused")
{
	StrandHoldState caller;
	caller.size = 0;
	CHECK_FALSE(writeSized(filledState(), caller));
	CHECK(caller.handle == 0);
	StrandHoldState own;
	CHECK_FALSE(readSized(caller, own));
}
