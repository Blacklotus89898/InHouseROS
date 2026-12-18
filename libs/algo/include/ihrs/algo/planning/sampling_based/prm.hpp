#pragma once
#include <cstdint>
#include <random>
#include <vector>
#include "ihrs/algo/common/types.hpp"
#include "ihrs/algo/planning/space.hpp"

namespace ihrs::algo::planning {

    struct PRMNode {
        int id;
        Vector2 pos;
        std::vector<int> neighbors; // IDs of connected nodes
    };

    /// Probabilistic roadmap: scatters free points once, links those that see each other,
    /// then answers each query with a shortest path through that graph.
    class PRM {
    public:
        // num_samples: How many points to try
        // connection_radius: Max distance to connect two points
        explicit PRM(int num_samples = 100, double connection_radius = 100.0,
                     std::uint32_t seed = 1);

        // Phase 1: Build the Roadmap (Slow, done once per map)
        void buildRoadmap(const Space& space);

        // Phase 2: Query path (Fast, done many times). Start, roadmap points, goal; empty
        // if they are not connected. Start and goal join every roadmap point they see
        // within connection_radius.
        std::vector<Vector2> plan(Vector2 start, Vector2 goal) const;

        // Get graph for visualization
        const std::vector<PRMNode>& getGraph() const { return nodes_; }

    private:
        std::vector<int> visibleNodes(Vector2 p) const;

        std::vector<PRMNode> nodes_;
        int num_samples_;
        double connection_radius_;
        std::mt19937 random_;
        Space space_;
    };
}
