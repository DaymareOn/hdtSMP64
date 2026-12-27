#include <doctest/doctest.h>

#include "hdtSkinnedMesh/hdtHang.h"

#include <limits>

using namespace hdt;

TEST_CASE("cloth hangs below the pin of its own column")
{
	// Bones 0 and 1 are pinned; 2 and 4 hang under 0, 3 and 5 under 1, with diagonals between the columns.
	const std::vector<bool> pinned{ true, true, false, false, false, false };
	const std::vector<HangSpring> springs{ { 4, 2, 3 }, { 5, 3, 3 }, { 0, 2, 3 }, { 1, 3, 3 }, { 0, 3, 5 }, { 1, 2, 5 }, { 2, 5, 5 }, { 3, 4, 5 }, { 2, 3, 4 } };
	const auto hangs = findHangs(pinned, springs);
	CHECK(hangs[0].pin == 0);
	CHECK(hangs[0].length == 0.0f);
	CHECK(hangs[4].pin == 0);
	CHECK(hangs[4].length == doctest::Approx(6.0f));
	CHECK(hangs[5].pin == 1);
	CHECK(hangs[5].length == doctest::Approx(6.0f));
}

TEST_CASE("a bone that nothing holds has no pin")
{
	const auto hangs = findHangs({ true, false, false }, { { 1, 2, 3 } });
	CHECK(hangs[1].pin == -1);
	CHECK(hangs[2].pin == -1);
}

TEST_CASE("a spring without a usable length holds nothing")
{
	constexpr float infinity = std::numeric_limits<float>::infinity();
	constexpr float nan = std::numeric_limits<float>::quiet_NaN();
	const auto hangs = findHangs({ true, false, false, false, false }, { { 0, 1, infinity }, { 0, 2, nan }, { 0, 3, 0 }, { 0, 4, std::numeric_limits<float>::max() } });
	for (std::size_t i = 1; i < hangs.size(); ++i) {
		CHECK(hangs[i].pin == -1);
	}
}

TEST_CASE("a hem on the ground slides back under its pin")
{
	const btVector3 up(0, 0, 1);
	const btVector3 rest(0, 0, -3);
	const auto slideForOneSecond = [&](int framesPerSecond) {
		btVector3 hem(16, 0, 0);
		for (int i = 0; i < framesPerSecond; ++i) {
			hem += slideToHang(hem, rest, up, 0.75f, -3.0f, 1.0f / static_cast<float>(framesPerSecond));
		}
		return hem.length();
	};
	CHECK(slideForOneSecond(30) < 3.0f);
	CHECK(slideForOneSecond(30) == doctest::Approx(slideForOneSecond(120)));
	CHECK(slideToHang({ 16, 0, 0 }, { 0, 0, 20 }, up, 0.75f, 20.0f, 1.0f).length() == 0.0f);
	CHECK(slideToHang({ 16, 0, 0 }, rest, { 1, 0, 0 }, 0.75f, -3.0f, 1.0f).length() == 0.0f);
}

TEST_CASE("a hem that slides back stops drifting out and keeps its other motion")
{
	const btVector3 slide(-0.5f, 0, 0);
	const btVector3 drifting(5, 2, 1);
	CHECK((drifting + stopAgainstSlide(drifting, slide) - btVector3(0, 2, 1)).length() < 0.001f);
	CHECK(stopAgainstSlide({ -5, 2, 1 }, slide).length() == 0.0f);
	CHECK(stopAgainstSlide(drifting, { 0, 0, 0 }).length() == 0.0f);
}
