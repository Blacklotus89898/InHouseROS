#pragma once
#include <cstdint>
#include <random>
#include <vector>
#include "ihrs/algo/common/types.hpp"
#include "ihrs/algo/planning/space.hpp"

namespace ihrs::algo::planning {

    // A node in the RRT Tree
    struct RRTNode {
        Vector2 pos;
        int parent_index; // Index in the node list (-1 for root)
    };

    /// Rapidly-exploring random tree: grows a tree from the start by random steps until
    /// a branch can see the goal. Fast, but its paths are far from the shortest.
    class RRT {
    public:
        // step_size: How far to extend the branch in one step
        // max_iter: Safety limit to prevent infinite loops
        // goal_bias: share of samples that are the goal itself
        // seed: the same seed gives the same tree
        explicit RRT(double step_size = 10.0, int max_iter = 5000, double goal_bias = 0.1,
                     std::uint32_t seed = 1);

        // --- Standard API (Blocking) ---
        /// Start, intermediate points, goal; empty if no path was found within max_iter,
        /// or if the start or goal is not free.
        std::vector<Vector2> plan(const Space& space, Vector2 start, Vector2 goal);

        // --- Incremental API (For Animation) ---
        // 1. Set the space, start and goal and clear previous tree
        void reset(const Space& space, Vector2 start, Vector2 goal);

        // 2. Perform ONE expansion step. Returns true if Goal is reached.
        bool step();

        // 3. Retrieve path once goal is reached (empty otherwise)
        std::vector<Vector2> getPath() const;

        // Get the full tree (for visualization)
        const std::vector<RRTNode>& getTree() const { return nodes_; }

    private:
        int getNearestNodeIndex(Vector2 point) const;
        Vector2 sample();

        std::vector<RRTNode> nodes_;
        double step_size_;
        int max_iter_;
        double goal_bias_;
        std::mt19937 random_;

        // State for Incremental Search
        Space space_;
        Vector2 start_;
        Vector2 goal_;
        bool goal_reached_ = false;
        bool valid_ = false; // start and goal are free
    };
}
