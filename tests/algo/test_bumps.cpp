#include <ihrs/algo/perception/bumps.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <vector>

using ihrs::algo::Vector2;
using ihrs::algo::perception::Bump;
using ihrs::algo::perception::ElevationMap;
using ihrs::algo::perception::findBumps;

namespace {

constexpr int kCells = 60; // 6 x 6 m at 0.1 m, origin (-3, -3)

/// A map whose cell (i, j) holds f(x, y) at the cell's centre.
ElevationMap mapOf(const std::function<double(double, double)>& f) {
    ElevationMap map(kCells, kCells, 0.1, Vector2(-3, -3));
    std::vector<double> h(kCells * kCells);
    for (int j = 0; j < kCells; ++j) {
        for (int i = 0; i < kCells; ++i) {
            h[j * kCells + i] = f(-3 + 0.1 * (i + 0.5), -3 + 0.1 * (j + 0.5));
        }
    }
    map.setHeights(h);
    return map;
}

/// 0.1 m above `ground` on the four cells around (0, 0) (centres at +-0.05), plus `x0`.
double rock(double x, double y, double x0, double rise) {
    return std::abs(x - x0) < 0.1 && std::abs(y) < 0.1 ? rise : 0.0;
}

} // namespace

TEST(Bumps, FindsABumpOnFlat) {
    const auto bumps = findBumps(mapOf([](double x, double y) { return rock(x, y, 0, 0.1); }));
    ASSERT_EQ(bumps.size(), 1U);
    EXPECT_NEAR(bumps[0].top.x(), 0.0, 0.1);
    EXPECT_NEAR(bumps[0].top.y(), 0.0, 0.1);
    EXPECT_NEAR(bumps[0].top.z(), 0.1, 1e-9);
    EXPECT_LE(bumps[0].size, 0.25);
    EXPECT_EQ(bumps[0].cells, 4);
}

TEST(Bumps, FindsABumpOnASlope) {
    const double rise = std::tan(15 * std::numbers::pi / 180);
    const auto bumps =
        findBumps(mapOf([&](double x, double y) { return rise * x + rock(x, y, 0, 0.1); }));
    ASSERT_EQ(bumps.size(), 1U);
    EXPECT_NEAR(bumps[0].top.x(), 0.0, 0.1);
    EXPECT_NEAR(bumps[0].top.y(), 0.0, 0.1);
}

TEST(Bumps, IgnoresASmallRise) {
    EXPECT_TRUE(findBumps(mapOf([](double x, double y) { return rock(x, y, 0, 0.03); })).empty());
}

TEST(Bumps, IgnoresAWideDome) {
    EXPECT_TRUE(findBumps(mapOf([](double x, double y) {
                    const double r2 = x * x + y * y;
                    return r2 < 1 ? 0.3 * (1 - r2) : 0.0;
                })).empty());
}

TEST(Bumps, IgnoresAPlainSlope) {
    const double rise = std::tan(20 * std::numbers::pi / 180);
    EXPECT_TRUE(findBumps(mapOf([&](double x, double) { return rise * x; })).empty());
}

TEST(Bumps, NeedsKnownRing) {
    // The rock is known, and only 3 cells around it: too few to judge.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto bumps = findBumps(mapOf([&](double x, double y) {
        if (std::abs(x) < 0.1 && std::abs(y) < 0.1) {
            return 0.1;
        }
        const bool kept = std::abs(y - 0.05) < 0.01 && (std::abs(x - 0.35) < 0.01 ||
                                                       std::abs(x + 0.35) < 0.01 ||
                                                       std::abs(x - 0.25) < 0.01);
        return kept ? 0.0 : nan;
    }));
    EXPECT_TRUE(bumps.empty());
}

TEST(Bumps, EmptyAndTinyMaps) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(findBumps(mapOf([&](double, double) { return nan; })).empty());
    ElevationMap one(1, 1, 0.1);
    one.setHeights({0.5});
    EXPECT_TRUE(findBumps(one).empty());
}

TEST(Bumps, TwoBumpsSorted) {
    const auto bumps = findBumps(mapOf([](double x, double y) {
        return rock(x, y, 1.5, 0.1) + rock(x, y, -1.5, 0.1);
    }));
    ASSERT_EQ(bumps.size(), 2U);
    EXPECT_NEAR(bumps[0].top.x(), -1.5, 0.1);
    EXPECT_NEAR(bumps[1].top.x(), 1.5, 0.1);
}
