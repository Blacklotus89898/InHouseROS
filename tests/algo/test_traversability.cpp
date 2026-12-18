#include <ihrs/algo/perception/traversability.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <vector>

using ihrs::algo::perception::ElevationMap;
using ihrs::algo::perception::traversability;
using ihrs::algo::perception::TraversabilityMap;

namespace {

constexpr int kSide = 40;
constexpr double kResolution = 0.1;
constexpr double kDegree = std::numbers::pi / 180;
const double kNaN = std::numeric_limits<double>::quiet_NaN();

/// A 40 x 40 map at 0.1 m whose heights come from f(x, y) at the cell centres.
ElevationMap map_of(const std::function<double(double, double)>& f) {
    ElevationMap map(kSide, kSide, kResolution);
    std::vector<double> heights(kSide * kSide);
    for (int j = 0; j < kSide; ++j) {
        for (int i = 0; i < kSide; ++i) {
            heights[j * kSide + i] = f((i + 0.5) * kResolution, (j + 0.5) * kResolution);
        }
    }
    map.setHeights(heights);
    return map;
}

double at(const std::vector<double>& v, int i, int j) { return v[j * kSide + i]; }
bool blocked(const TraversabilityMap& t, int i, int j) { return t.blocked[j * kSide + i] != 0; }

} // namespace

TEST(Traversability, FlatPlaneHasZeroSlope) {
    const TraversabilityMap t = traversability(map_of([](double, double) { return 0.2; }));
    for (int j = 3; j < kSide - 3; ++j) {
        for (int i = 3; i < kSide - 3; ++i) {
            ASSERT_TRUE(t.known(i, j));
            EXPECT_LT(at(t.slope, i, j), 1e-9);
            EXPECT_LT(at(t.cost, i, j), 1e-9);
            EXPECT_FALSE(blocked(t, i, j));
        }
    }
}

TEST(Traversability, RampAngleWithinOneDegree) {
    const double rise = std::tan(15 * kDegree);
    const TraversabilityMap t = traversability(map_of([rise](double x, double) {
        return rise * x;
    }));
    EXPECT_NEAR(at(t.slope, 20, 20), 15 * kDegree, 1 * kDegree);
    EXPECT_FALSE(blocked(t, 20, 20));
}

TEST(Traversability, SteepRampIsBlocked) {
    const double rise = std::tan(30 * kDegree);
    const TraversabilityMap t = traversability(map_of([rise](double x, double) {
        return rise * x;
    }));
    EXPECT_TRUE(blocked(t, 20, 20));
    EXPECT_DOUBLE_EQ(at(t.cost, 20, 20), 1.0);
}

TEST(Traversability, StepAboveMaxBlocks) {
    const TraversabilityMap t = traversability(map_of([](double x, double) {
        return x < 20 * kResolution ? 0.0 : 0.2;
    }));
    EXPECT_TRUE(blocked(t, 19, 20));
    EXPECT_TRUE(blocked(t, 20, 20));
    EXPECT_FALSE(blocked(t, 5, 20));
}

TEST(Traversability, UnknownStaysUnknown) {
    // Only a 3 x 3 patch around (20, 20) is known.
    const TraversabilityMap t = traversability(map_of([](double x, double y) {
        const bool patch = std::abs(x - 2.05) < 0.15 && std::abs(y - 2.05) < 0.15;
        return patch ? 0.1 : kNaN;
    }));
    EXPECT_TRUE(t.known(20, 20));
    EXPECT_FALSE(t.known(5, 5));
    EXPECT_FALSE(blocked(t, 5, 5));
    EXPECT_TRUE(std::isnan(at(t.cost, 5, 5)));
}

TEST(Traversability, FewKnownCellsStayUnknown) {
    const TraversabilityMap t = traversability(map_of([](double x, double y) {
        const bool two = std::abs(y - 2.05) < 0.01 && (std::abs(x - 2.05) < 0.01 ||
                                                       std::abs(x - 2.15) < 0.01);
        return two ? 0.1 : kNaN;
    }));
    EXPECT_FALSE(t.known(20, 20));
    EXPECT_FALSE(t.known(21, 20));
}

TEST(Traversability, EdgeCellsUseExistingNeighbours) {
    const double rise = std::tan(15 * kDegree);
    const TraversabilityMap t = traversability(map_of([rise](double x, double) {
        return rise * x;
    }));
    ASSERT_TRUE(t.known(0, 0));
    EXPECT_NEAR(at(t.slope, 0, 0), 15 * kDegree, 1 * kDegree);
}
