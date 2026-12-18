#include "ihrs/algo/perception/occupancy_grid.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <vector>

using ihrs::algo::Pose2D;
using ihrs::algo::Vector2;
using ihrs::algo::perception::OccupancyGrid;

namespace {

/// A 10 m x 10 m grid of 0.1 m cells centred on the world origin.
OccupancyGrid centred() { return OccupancyGrid(100, 100, 0.1, Vector2(-5.0, -5.0)); }

} // namespace

TEST(OccupancyGridTest, AWallAheadIsOccupiedAndTheWayThereFree) {
    OccupancyGrid grid = centred();
    for (int i = 0; i < 5; ++i) {
        grid.update(Pose2D(0, 0, 0), {Vector2(2.05, 0.05)});
    }
    EXPECT_TRUE(grid.isOccupied(2.05, 0.05));
    EXPECT_GT(grid.probability(2.05, 0.05), 0.9);
    for (double x = 0.05; x < 1.95; x += 0.1) {
        EXPECT_LT(grid.probability(x, 0.05), 0.2) << x;
        EXPECT_FALSE(grid.isOccupied(x, 0.05)) << x;
    }
    EXPECT_DOUBLE_EQ(grid.probability(3.05, 0.05), 0.5); // behind the wall: unknown
    EXPECT_DOUBLE_EQ(grid.probability(0.05, 2.05), 0.5); // never seen
}

TEST(OccupancyGridTest, NegativeCoordinatesLandInTheirOwnCells) {
    OccupancyGrid grid = centred();
    grid.update(Pose2D(0, 0, 0), {Vector2(-0.05, -0.05)});
    // A cast would have put -0.05 in the same cell as +0.05.
    EXPECT_TRUE(grid.isOccupied(-0.05, -0.05));
    EXPECT_FALSE(grid.isOccupied(0.05, 0.05));
    EXPECT_FALSE(grid.isOccupied(-0.15, -0.05));
}

TEST(OccupancyGridTest, MissesOnlyClear) {
    OccupancyGrid grid = centred();
    grid.update(Pose2D(0, 0, 0), {}, {Vector2(0.05, 3.05)});
    EXPECT_LT(grid.probability(0.05, 1.05), 0.5);
    EXPECT_LT(grid.probability(0.05, 3.05), 0.5); // the end of a miss is free too
    EXPECT_FALSE(grid.isOccupied(0.05, 3.05));
}

TEST(OccupancyGridTest, PointsOutsideTheGridChangeOnlyCellsInside) {
    OccupancyGrid grid = centred();
    const double inf = std::numeric_limits<double>::infinity();
    grid.update(Pose2D(0, 0, 0), {Vector2(50.0, 0.05), Vector2(1e300, 1e300), Vector2(inf, 0)},
                {Vector2(-1e12, 0.05)});
    grid.update(Pose2D(-20, 1.05, 0), {Vector2(1.05, 1.05)}); // robot outside, hit inside
    grid.update(Pose2D(1e300, 2.05, 0), {Vector2(1.05, 2.05)}); // even far outside
    EXPECT_LT(grid.probability(4.95, 0.05), 0.5);  // last cell inside, on the way out
    EXPECT_FALSE(grid.isOccupied(4.95, 0.05));     // the hit itself was outside
    EXPECT_TRUE(grid.isOccupied(1.05, 1.05));
    EXPECT_LT(grid.probability(-4.95, 1.05), 0.5); // the way in was seen
    EXPECT_TRUE(grid.isOccupied(1.05, 2.05));
    EXPECT_TRUE(grid.isOccupied(50.0, 0.05));      // outside counts as occupied
    EXPECT_DOUBLE_EQ(grid.probability(50.0, 0.05), 0.5);
}

TEST(OccupancyGridTest, CellsSaturateAndCanStillChange) {
    OccupancyGrid grid = centred();
    for (int i = 0; i < 1000; ++i) {
        grid.update(Pose2D(0, 0, 0), {Vector2(1.05, 0.05)});
    }
    for (int i = 0; i < 60; ++i) { // the obstacle moved away
        grid.update(Pose2D(0, 0, 0), {}, {Vector2(2.05, 0.05)});
    }
    EXPECT_FALSE(grid.isOccupied(1.05, 0.05));
}

TEST(OccupancyGridTest, DefaultOriginIsTheWorldOrigin) {
    OccupancyGrid grid(10, 10, 0.5);
    grid.update(Pose2D(0.25, 0.25, 0), {Vector2(4.75, 0.25)});
    EXPECT_TRUE(grid.isOccupied(4.75, 0.25));
    EXPECT_TRUE(grid.isOccupied(-0.25, 0.25)); // outside
    EXPECT_EQ(grid.getData().size(), 100U);
}
