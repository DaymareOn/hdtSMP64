#include <doctest/doctest.h>

#include "hdtSkinnedMesh/hdtSegmentPush.h"

using namespace hdt;

namespace
{
	float gap(const btVector3& a1, const btVector3& b1, const btVector3& a2, const btVector3& b2, const SegmentParameters& at)
	{
		return (a1.lerp(b1, at.s) - a2.lerp(b2, at.t)).length();
	}
}

TEST_CASE("crossing segments meet where they cross")
{
	const auto at = closestOnSegments({ -1, 0, 0 }, { 3, 0, 0 }, { 0, -2, 1 }, { 0, 2, 1 });
	CHECK(at.s == doctest::Approx(0.25f));
	CHECK(at.t == doctest::Approx(0.5f));
}

TEST_CASE("the closest point on a segment without length is that point")
{
	const btVector3 point(2, 5, 0);
	CHECK(closestOnSegments({ 0, 0, 0 }, { 4, 0, 0 }, point, point).s == doctest::Approx(0.5f));
	const auto at = closestOnSegments(point, point, { 0, 0, 0 }, { 4, 0, 0 });
	CHECK(at.s == 0.0f);
	CHECK(at.t == doctest::Approx(0.5f));
	CHECK(closestOnSegments(point, point, point, point).t == 0.0f);
}

TEST_CASE("no other pair of points is closer")
{
	const btVector3 ends[] = { { 0, 0, 0 }, { 4, 1, 0 }, { 5, -3, 2 }, { -2, 6, 1 }, { 1, 1, 7 }, { 4, 1, 0.5f }, { 8, 2, 0 } };
	for (const auto& a1 : ends) {
		for (const auto& b1 : ends) {
			for (const auto& a2 : ends) {
				for (const auto& b2 : ends) {
					const float found = gap(a1, b1, a2, b2, closestOnSegments(a1, b1, a2, b2));
					float best = found;
					for (int i = 0; i <= 20; ++i) {
						for (int j = 0; j <= 20; ++j) {
							best = std::min(best, gap(a1, b1, a2, b2, { i / 20.0f, j / 20.0f }));
						}
					}
					CHECK(found <= best + 1e-3f);
				}
			}
		}
	}
}

TEST_CASE("a push moves the point on the segment by exactly one unit")
{
	for (const float t : { 0.0f, 0.3f, 0.5f, 1.0f }) {
		const auto shares = shareSegmentPush(t, 1.0f, 3.0f);
		REQUIRE(shares);
		CHECK(shares->a * (1.0f - t) + shares->b * t == doctest::Approx(1.0f));
	}
	const auto pinned = shareSegmentPush(0.5f, 0.0f, 1.0f);
	REQUIRE(pinned);
	CHECK(pinned->a == 0.0f);
	CHECK(pinned->b == doctest::Approx(2.0f));
}

TEST_CASE("a push next to a pinned end does not fling the free end")
{
	const auto shares = shareSegmentPush(0.01f, 0.0f, 1.0f);
	REQUIRE(shares);
	CHECK(shares->b == doctest::Approx(4.0f));
}

TEST_CASE("a segment that cannot move takes no push")
{
	CHECK_FALSE(shareSegmentPush(0.5f, 0.0f, 0.0f));
	CHECK_FALSE(shareSegmentPush(0.0f, 0.0f, 1.0f));
}

TEST_CASE("touching segments are taken apart across both of them")
{
	const btVector3 directions[] = { { 20, 0, 0 }, { 0, 0, 20 }, { 0, 0, -3 }, { 1, 2, 3 }, { 0.1f, 0, 5 }, { -20, 0, 0 } };
	for (const auto& a : directions) {
		for (const auto& b : directions) {
			const btVector3 away = separatingDirection(a, b);
			CHECK(away.length() == doctest::Approx(1.0f));
			CHECK(std::abs(away.dot(a.normalized())) < 1e-3f);
			CHECK(std::abs(away.dot(b.normalized())) < 1e-3f);
		}
		const btVector3 none(0, 0, 0);
		CHECK(std::abs(separatingDirection(a, none).dot(a.normalized())) < 1e-3f);
	}
	CHECK(separatingDirection({ 0, 0, 0 }, { 0, 0, 0 }).z() == 1.0f);
}
