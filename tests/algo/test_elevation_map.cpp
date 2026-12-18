#include <ihrs/algo/perception/elevation_map.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using ihrs::algo::Vector2;
using ihrs::algo::Vector3;
using ihrs::algo::perception::ElevationMap;

namespace {

ElevationMap small_map() { return ElevationMap(10, 10, 0.1); }

const Vector3 kSensor(0.0, 0.0, 1.0);

} // namespace

TEST(ElevationMap, UnseenCellsAreUnknown) {
    const ElevationMap map = small_map();
    EXPECT_FALSE(map.isKnown(3, 3));
    EXPECT_TRUE(std::isnan(map.height(3, 3)));
    EXPECT_TRUE(std::isnan(map.variance(3, 3)));
}

TEST(ElevationMap, FirstPointSetsHeight) {
    ElevationMap map = small_map();
    map.addPoints(kSensor, {Vector3(0.55, 0.55, 0.3)});
    int i = -1;
    int j = -1;
    ASSERT_TRUE(map.cellOf(0.55, 0.55, i, j));
    EXPECT_EQ(i, 5);
    EXPECT_EQ(j, 5);
    EXPECT_TRUE(map.isKnown(5, 5));
    EXPECT_DOUBLE_EQ(map.height(5, 5), 0.3);
    EXPECT_GT(map.variance(5, 5), 0.0);
}

TEST(ElevationMap, RepeatedPointsShrinkVariance) {
    ElevationMap map = small_map();
    double previous = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 5; ++k) {
        map.addPoints(kSensor, {Vector3(0.55, 0.55, 0.3)});
        EXPECT_LT(map.variance(5, 5), previous);
        previous = map.variance(5, 5);
        EXPECT_NEAR(map.height(5, 5), 0.3, 1e-9);
    }
}

TEST(ElevationMap, MeasurementsAverage) {
    ElevationMap map = small_map();
    // Same distance from the sensor, so the same weight.
    map.addPoints(Vector3(0.55, 0.55, 1.0), {Vector3(0.55, 0.55, 0.30)});
    map.addPoints(Vector3(0.55, 0.55, 1.02), {Vector3(0.55, 0.55, 0.32)});
    EXPECT_NEAR(map.height(5, 5), 0.31, 1e-9);
}

TEST(ElevationMap, ClearlyHigherPointReplaces) {
    ElevationMap map = small_map();
    for (int k = 0; k < 5; ++k) {
        map.addPoints(kSensor, {Vector3(0.55, 0.55, 0.0)});
    }
    map.addPoints(kSensor, {Vector3(0.55, 0.55, 0.5)}); // a rock
    EXPECT_DOUBLE_EQ(map.height(5, 5), 0.5);
}

TEST(ElevationMap, ClearlyLowerPointIsIgnored) {
    ElevationMap map = small_map();
    for (int k = 0; k < 5; ++k) {
        map.addPoints(kSensor, {Vector3(0.55, 0.55, 0.3)});
    }
    map.addPoints(kSensor, {Vector3(0.55, 0.55, -0.5)});
    EXPECT_NEAR(map.height(5, 5), 0.3, 1e-9);
}

TEST(ElevationMap, IgnoresPointsOutsideAndNonFinite) {
    ElevationMap map = small_map();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    map.addPoints(kSensor, {Vector3(-1, 0, 0), Vector3(5, 5, 0), Vector3(0.15, 0.15, nan),
                            Vector3(inf, 0.15, 0)});
    map.addPoints(Vector3(nan, 0, 0), {Vector3(0.15, 0.15, 0.1)}); // unknown range
    for (int j = 0; j < map.getHeight(); ++j) {
        for (int i = 0; i < map.getWidth(); ++i) {
            EXPECT_FALSE(map.isKnown(i, j)) << i << "," << j;
        }
    }
}

TEST(ElevationMap, SetHeightsFillsAndMarksNonFiniteUnknown) {
    ElevationMap map(2, 2, 0.1);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    map.setHeights({0.1, nan, 0.3, inf});
    EXPECT_TRUE(map.isKnown(0, 0));
    EXPECT_DOUBLE_EQ(map.height(0, 0), 0.1);
    EXPECT_FALSE(map.isKnown(1, 0));
    EXPECT_TRUE(map.isKnown(0, 1));
    EXPECT_DOUBLE_EQ(map.height(0, 1), 0.3);
    EXPECT_FALSE(map.isKnown(1, 1));
    EXPECT_THROW(map.setHeights({0.1, 0.2}), std::invalid_argument);
}

TEST(ElevationMap, RejectsBadGrid) {
    EXPECT_THROW(ElevationMap(0, 10, 0.1), std::invalid_argument);
    EXPECT_THROW(ElevationMap(10, -1, 0.1), std::invalid_argument);
    EXPECT_THROW(ElevationMap(10, 10, 0.0), std::invalid_argument);
}
