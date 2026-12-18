#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include "ihrs/algo/common/types.hpp"
#include "ihrs/algo/perception/elevation_map.hpp"

namespace ihrs::algo::perception {

    /// What the robot can drive over.
    struct TraversabilityParams {
        double max_slope = 0.4363;     ///< rad (25°): steeper is blocked
        double max_step = 0.15;        ///< m: a higher jump to a neighbour is blocked
        double footprint_radius = 0.3; ///< m: the slope is fitted over this disc
    };

    /// How drivable each cell of an elevation map is. Same grid as the map; vectors are
    /// row-major (cell (i, j) at j * width + i).
    struct TraversabilityMap {
        int width{0};
        int height{0};
        double resolution{0};
        Vector2 origin{0.0, 0.0};
        std::vector<double> slope;         ///< rad; NaN where unknown
        std::vector<double> step;          ///< m; NaN where unknown
        std::vector<double> cost;          ///< 0 (flat) to 1 (blocked); NaN where unknown
        std::vector<std::uint8_t> blocked; ///< 1: too steep or too high a step

        /// Whether the cell could be judged; false outside the grid.
        bool known(int i, int j) const {
            return i >= 0 && j >= 0 && i < width && j < height &&
                   !std::isnan(cost[static_cast<std::size_t>(j * width + i)]);
        }
    };

    /// Slope, step and cost of every cell. The slope comes from a plane fitted to the known
    /// cells within `footprint_radius`; a cell that is unknown, or has fewer than three known
    /// cells around it to fit, stays unknown (and not blocked).
    TraversabilityMap traversability(const ElevationMap& map,
                                     const TraversabilityParams& params = {});

}
