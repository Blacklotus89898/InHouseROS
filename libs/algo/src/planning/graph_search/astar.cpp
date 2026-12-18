#include "ihrs/algo/planning/graph_search/astar.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>

namespace ihrs::algo::planning {

    namespace {
        // Helper struct for Priority Queue
        struct Node {
            GridPoint point;
            double f_score; // f = g + h
            double g_score; // when pushed: older entries for the same cell are skipped

            // Priority queue orders by greatest value, so we flip operator to make it a Min-Queue
            bool operator>(const Node& other) const { return f_score > other.f_score; }
        };
    }

    double AStar::heuristic(GridPoint a, GridPoint b, bool diagonal) {
        const double dx = std::abs(a.x - b.x);
        const double dy = std::abs(a.y - b.y);
        if (!diagonal) return dx + dy;
        return std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
    }

    std::vector<GridPoint> AStar::plan(const GridMap& map, GridPoint start, GridPoint goal,
                                       bool diagonal) {
        if (map.isObstacle(start.x, start.y) || map.isObstacle(goal.x, goal.y)) return {};

        // Cost so far and where we came from, per cell (the grid is small and dense).
        const auto index = [&](GridPoint p) {
            return static_cast<std::size_t>(p.y) * map.width + p.x;
        };
        std::vector<double> g_score(static_cast<std::size_t>(map.width) * map.height,
                                    std::numeric_limits<double>::infinity());
        std::vector<GridPoint> came_from(g_score.size(), GridPoint{-1, -1});

        std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open_set;
        g_score[index(start)] = 0.0;
        open_set.push({start, heuristic(start, goal, diagonal), 0.0});

        static constexpr int kMoves[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1},
                                             {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
        while (!open_set.empty()) {
            const Node top = open_set.top();
            open_set.pop();
            const GridPoint current = top.point;
            if (top.g_score > g_score[index(current)]) continue; // a better entry came first

            // Goal Reached?
            if (current == goal) {
                std::vector<GridPoint> path{current};
                while (path.back() != start) path.push_back(came_from[index(path.back())]);
                std::reverse(path.begin(), path.end());
                return path;
            }

            for (int m = 0; m < (diagonal ? 8 : 4); ++m) {
                const GridPoint next{current.x + kMoves[m][0], current.y + kMoves[m][1]};
                if (map.isObstacle(next.x, next.y)) continue;
                const bool diagonal_move = m >= 4;
                if (diagonal_move && (map.isObstacle(next.x, current.y) ||
                                      map.isObstacle(current.x, next.y))) {
                    continue; // would clip the corner of an obstacle
                }
                const double new_cost =
                    g_score[index(current)] + (diagonal_move ? std::sqrt(2.0) : 1.0);
                if (new_cost < g_score[index(next)]) {
                    g_score[index(next)] = new_cost;
                    came_from[index(next)] = current;
                    open_set.push({next, new_cost + heuristic(next, goal, diagonal), new_cost});
                }
            }
        }

        return {}; // No path found
    }
}
