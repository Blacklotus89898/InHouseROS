#include "ihrs/algo/planning/graph_search/astar.hpp"
#include "ihrs/algo/planning/sampling_based/prm.hpp"
#include "ihrs/algo/planning/sampling_based/rrt.hpp"
#include "ihrs/algo/planning/sampling_based/rrt_star.hpp"
#include "ihrs/algo/planning/space.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using namespace ihrs::algo;
using namespace ihrs::algo::planning;

namespace {

/// 10 m x 10 m with a wall at x = 5, open only above y = 8 (or nowhere). `shrink` makes
/// the wall smaller on every side.
Space wallSpace(bool gap = true, double shrink = 0.0) {
    Space s;
    s.min = Vector2(0, 0);
    s.max = Vector2(10, 10);
    s.resolution = 0.05;
    s.is_free = [gap, shrink](const Vector2& p) {
        return !(std::abs(p.x() - 5.0) < 0.1 - shrink && (!gap || p.y() < 8.0 - shrink));
    };
    return s;
}

const Vector2 kStart(1, 1);
const Vector2 kGoal(9, 1);
// Through the corner of the wall at (5, 8): no path can be shorter.
const double kShortest = 2 * std::hypot(4.0, 7.0);

/// Starts at the start, ends at the goal, and every segment is free when tested finely.
/// A segment tested every `resolution` may still clip a corner by less than that, so
/// the fine test uses the wall shrunk by one resolution.
void expectValid(const std::vector<Vector2>& path, const Space& space) {
    ASSERT_GE(path.size(), 2U);
    EXPECT_TRUE(path.front().isApprox(kStart));
    EXPECT_TRUE(path.back().isApprox(kGoal));
    Space fine = wallSpace(true, space.resolution);
    fine.resolution = 0.001;
    for (std::size_t i = 1; i < path.size(); ++i) {
        EXPECT_TRUE(fine.segmentFree(path[i - 1], path[i])) << "segment " << i;
    }
    EXPECT_GE(pathLength(path), kShortest - 1e-6);
}

} // namespace

TEST(SpaceTest, SegmentsAreTestedAlongTheirLength) {
    const Space s = wallSpace();
    EXPECT_TRUE(s.pointFree(Vector2(4.5, 1)));
    EXPECT_TRUE(s.pointFree(Vector2(5.5, 1)));
    EXPECT_FALSE(s.segmentFree(Vector2(4.5, 1), Vector2(5.5, 1))); // ends free, middle not
    EXPECT_TRUE(s.segmentFree(Vector2(4.5, 9), Vector2(5.5, 9)));  // through the gap
    EXPECT_FALSE(s.pointFree(Vector2(11, 1)));                      // outside
    EXPECT_NEAR(pathLength({Vector2(0, 0), Vector2(3, 4), Vector2(3, 5)}), 6.0, 1e-12);
}

TEST(SpaceTest, OutsideCircles) {
    const auto free = outsideCircles({Vector2(0, 0)}, 1.0);
    EXPECT_FALSE(free(Vector2(0.5, 0)));
    EXPECT_TRUE(free(Vector2(1.5, 0)));
}

TEST(RRTTest, FindsAFreePathAroundAThinWall) {
    RRT rrt(0.5, 20000);
    expectValid(rrt.plan(wallSpace(), kStart, kGoal), wallSpace());
}

TEST(RRTTest, SameSeedSamePath) {
    RRT a(0.5, 20000, 0.1, 7);
    RRT b(0.5, 20000, 0.1, 7);
    EXPECT_EQ(a.plan(wallSpace(), kStart, kGoal), b.plan(wallSpace(), kStart, kGoal));
}

TEST(RRTTest, IncrementalStepsReachTheGoal) {
    RRT rrt(0.5, 20000);
    rrt.reset(wallSpace(), kStart, kGoal);
    bool reached = false;
    for (int i = 0; i < 20000 && !reached; ++i) reached = rrt.step();
    ASSERT_TRUE(reached);
    expectValid(rrt.getPath(), wallSpace());
}

TEST(RRTStarTest, FindsANearlyShortestPath) {
    RRTStar rrt_star(0.5, 2500, 1.5);
    const auto path = rrt_star.plan(wallSpace(), kStart, kGoal);
    expectValid(path, wallSpace());
    EXPECT_LT(pathLength(path), 1.2 * kShortest);
}

TEST(RRTStarTest, CostsMatchTheTreeAfterRewiring) {
    RRTStar rrt_star(0.5, 1000, 1.5);
    (void)rrt_star.plan(wallSpace(), kStart, kGoal);
    for (const auto& n : rrt_star.getTree()) {
        if (n.parent_index < 0) continue;
        const auto& parent = rrt_star.getTree()[n.parent_index];
        EXPECT_NEAR(n.cost, parent.cost + (n.pos - parent.pos).norm(), 1e-9) << n.id;
    }
}

TEST(PRMTest, FindsAFreePathAndAnswersManyQueries) {
    PRM prm(600, 1.5);
    prm.buildRoadmap(wallSpace());
    expectValid(prm.plan(kStart, kGoal), wallSpace());
    EXPECT_EQ(prm.plan(Vector2(1, 2), Vector2(2, 2)).size(), 2U); // in sight: a straight line
}

TEST(PlannersTest, AllGiveUpWhenTheWallIsClosed) {
    const Space closed = wallSpace(false);
    EXPECT_TRUE(RRT(0.5, 3000).plan(closed, kStart, kGoal).empty());
    EXPECT_TRUE(RRTStar(0.5, 1000, 1.5).plan(closed, kStart, kGoal).empty());
    PRM prm(300, 1.5);
    prm.buildRoadmap(closed);
    EXPECT_TRUE(prm.plan(kStart, kGoal).empty());
}

TEST(PlannersTest, AllRefuseAStartOrGoalInsideAnObstacle) {
    const Vector2 inside(5, 1);
    EXPECT_TRUE(RRT(0.5).plan(wallSpace(), inside, kGoal).empty());
    EXPECT_TRUE(RRTStar(0.5, 100, 1.5).plan(wallSpace(), kStart, inside).empty());
    PRM prm(100, 1.5);
    prm.buildRoadmap(wallSpace());
    EXPECT_TRUE(prm.plan(inside, kGoal).empty());
}

namespace {

/// The wall on a grid of 0.1 m cells.
GridMap wallGrid() {
    GridMap map(100, 100);
    for (int y = 0; y < 80; ++y) {
        map.setObstacle(49, y);
        map.setObstacle(50, y);
    }
    return map;
}

double gridLength(const std::vector<GridPoint>& path) {
    double total = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        total += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    }
    return total;
}

} // namespace

TEST(AStarTest, FourConnectedPathIsTheManhattanShortest) {
    const auto path = AStar::plan(wallGrid(), {10, 10}, {90, 10});
    ASSERT_FALSE(path.empty());
    EXPECT_EQ(path.front(), (GridPoint{10, 10}));
    EXPECT_EQ(path.back(), (GridPoint{90, 10}));
    EXPECT_DOUBLE_EQ(gridLength(path), 80 + 2 * 70); // over, up to row 80 and back down
}

TEST(AStarTest, DiagonalPathIsShorterAndNeverCutsACorner) {
    const GridMap map = wallGrid();
    const auto path = AStar::plan(map, {10, 10}, {90, 10}, true);
    ASSERT_FALSE(path.empty());
    EXPECT_LT(gridLength(path), 80 + 2 * 70);
    for (std::size_t i = 1; i < path.size(); ++i) {
        const GridPoint a = path[i - 1];
        const GridPoint b = path[i];
        EXPECT_LE(std::abs(a.x - b.x) + std::abs(a.y - b.y), 2);
        EXPECT_FALSE(map.isObstacle(b.x, b.y));
        EXPECT_FALSE(map.isObstacle(a.x, b.y) || map.isObstacle(b.x, a.y));
    }
}

TEST(AStarTest, NoPathThroughAClosedWallOrFromAnObstacle) {
    GridMap closed = wallGrid();
    for (int y = 80; y < 100; ++y) closed.setObstacle(50, y);
    EXPECT_TRUE(AStar::plan(closed, {10, 10}, {90, 10}, true).empty());
    EXPECT_TRUE(AStar::plan(wallGrid(), {50, 10}, {90, 10}).empty());
}
