#pragma once
#include <cstdint>
#include <random>
#include <vector>
#include "ihrs/algo/common/types.hpp"
#include "ihrs/algo/planning/space.hpp"

namespace ihrs::algo::planning {

    struct RRTStarNode {
        int id;
        Vector2 pos;
        int parent_index;
        double cost; // Total distance from Start
        std::vector<int> children;
    };

    /// RRT that keeps improving: each new node picks the cheapest parent nearby, and
    /// nearby nodes switch to it when that is shorter. Uses all max_iter samples, so its
    /// paths approach the shortest one, at a higher cost in time.
    class RRTStar {
    public:
        // rewire_radius: How far to look for shortcuts
        explicit RRTStar(double step_size = 15.0, int max_iter = 5000,
                         double rewire_radius = 40.0, double goal_bias = 0.05,
                         std::uint32_t seed = 1);

        /// Start, intermediate points, goal; empty if none was found.
        std::vector<Vector2> plan(const Space& space, Vector2 start, Vector2 goal);

        const std::vector<RRTStarNode>& getTree() const { return nodes_; }

    private:
        int getNearestNodeIndex(Vector2 point) const;
        std::vector<int> getNearbyNodeIndices(Vector2 point, double radius) const;
        void setParent(int node, int parent, double cost);

        std::vector<RRTStarNode> nodes_;
        double step_size_;
        int max_iter_;
        double rewire_radius_;
        double goal_bias_;
        std::mt19937 random_;
    };
}
