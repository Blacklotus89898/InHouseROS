#pragma once
#include <vector>
#include "ihrs/algo/planning/graph_search/grid_map.hpp"

namespace ihrs::algo::planning {

    class AStar {
    public:
        /// Shortest path of grid cells from start to goal, both included; empty if there is
        /// none or either is an obstacle. With `diagonal`, also moves diagonally (cost
        /// sqrt(2)) where both cells beside the move are free, so it never cuts a corner.
        static std::vector<GridPoint> plan(const GridMap& map, GridPoint start, GridPoint goal,
                                           bool diagonal = false);

    private:
        // Heuristic: Manhattan distance on a 4-connected grid, octile on an 8-connected one
        static double heuristic(GridPoint a, GridPoint b, bool diagonal);
    };

}
