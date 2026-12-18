#pragma once
#include <vector>
#include "ihrs/algo/common/types.hpp"
#include "ihrs/algo/perception/elevation_map.hpp"

namespace ihrs::algo::perception {

    /// How a small object stands out of the ground around it.
    struct BumpParams {
        double min_rise = 0.04;   ///< m above the ring's median
        double ring_radius = 0.4; ///< m; the ring holds the cells from ring_radius - 2 resolution
        double max_size = 0.3;    ///< m across; wider groups are not small objects
        int min_ring_cells = 6;   ///< known ring cells needed to judge a cell
    };

    /// One small object: its highest cell's centre and height, its size across, its cells.
    struct Bump {
        Vector3 top;
        double size;
        int cells;
    };

    /// Small objects in a height map, such as rocks a gripper can take. A known cell is raised
    /// when it stands more than min_rise above the median of the known cells on a ring around
    /// it (the median follows a slope and ignores the object). Raised cells touching each other
    /// (8 ways) form one object; objects wider than max_size are left out. Sorted by top x,
    /// then y.
    std::vector<Bump> findBumps(const ElevationMap& map, const BumpParams& params = {});

} // namespace ihrs::algo::perception
