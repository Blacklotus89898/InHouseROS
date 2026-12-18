#include "ihrs/algo/planning/sampling_based/rrt_star.hpp"
#include <algorithm>
#include <limits>

namespace ihrs::algo::planning {

    RRTStar::RRTStar(double step_size, int max_iter, double rewire_radius, double goal_bias,
                     std::uint32_t seed)
        : step_size_(step_size), max_iter_(max_iter), rewire_radius_(rewire_radius),
          goal_bias_(goal_bias), random_(seed) {}

    int RRTStar::getNearestNodeIndex(Vector2 point) const {
        int min_idx = 0;
        double min_dist = std::numeric_limits<double>::max();
        for (const auto& node : nodes_) {
            const double d = (node.pos - point).squaredNorm();
            if (d < min_dist) {
                min_dist = d;
                min_idx = node.id;
            }
        }
        return min_idx;
    }

    std::vector<int> RRTStar::getNearbyNodeIndices(Vector2 point, double radius) const {
        std::vector<int> indices;
        for (const auto& node : nodes_) {
            if ((node.pos - point).squaredNorm() <= radius * radius) indices.push_back(node.id);
        }
        return indices;
    }

    void RRTStar::setParent(int node, int parent, double cost) {
        RRTStarNode& n = nodes_[node];
        if (n.parent_index >= 0) {
            auto& siblings = nodes_[n.parent_index].children;
            siblings.erase(std::remove(siblings.begin(), siblings.end(), node), siblings.end());
        }
        n.parent_index = parent;
        nodes_[parent].children.push_back(node);
        // The whole subtree gets cheaper by the same amount.
        const double change = cost - n.cost;
        std::vector<int> todo{node};
        while (!todo.empty()) {
            const int i = todo.back();
            todo.pop_back();
            nodes_[i].cost += change;
            todo.insert(todo.end(), nodes_[i].children.begin(), nodes_[i].children.end());
        }
    }

    std::vector<Vector2> RRTStar::plan(const Space& space, Vector2 start, Vector2 goal) {
        nodes_.clear();
        nodes_.push_back({0, start, -1, 0.0, {}}); // Root
        if (!space.pointFree(start) || !space.pointFree(goal)) return {};
        if (space.segmentFree(start, goal)) return {start, goal};

        std::uniform_real_distribution<double> unit(0.0, 1.0);
        for (int i = 0; i < max_iter_; ++i) {
            Vector2 target = goal;
            if (unit(random_) >= goal_bias_) {
                target = Vector2(space.min.x() + unit(random_) * (space.max.x() - space.min.x()),
                                 space.min.y() + unit(random_) * (space.max.y() - space.min.y()));
            }
            const int nearest_idx = getNearestNodeIndex(target);
            const Vector2 nearest_pos = nodes_[nearest_idx].pos;
            Vector2 direction = target - nearest_pos;
            const double len = direction.norm();
            if (len < 1e-12) continue;
            if (len > step_size_) direction *= step_size_ / len;
            const Vector2 new_pos = nearest_pos + direction;
            if (!space.segmentFree(nearest_pos, new_pos)) continue;

            // The cheapest parent in reach.
            const std::vector<int> nearby = getNearbyNodeIndices(new_pos, rewire_radius_);
            int best_parent = nearest_idx;
            double min_cost = nodes_[nearest_idx].cost + direction.norm();
            for (int idx : nearby) {
                const double c = nodes_[idx].cost + (nodes_[idx].pos - new_pos).norm();
                if (c < min_cost && space.segmentFree(nodes_[idx].pos, new_pos)) {
                    min_cost = c;
                    best_parent = idx;
                }
            }
            const int id = static_cast<int>(nodes_.size());
            nodes_.push_back({id, new_pos, best_parent, min_cost, {}});
            nodes_[best_parent].children.push_back(id);

            // Rewire: neighbours that get cheaper through the new node.
            for (int idx : nearby) {
                if (idx == best_parent) continue;
                const double c = min_cost + (new_pos - nodes_[idx].pos).norm();
                if (c < nodes_[idx].cost && space.segmentFree(new_pos, nodes_[idx].pos)) {
                    setParent(idx, id, c);
                }
            }
        }

        // The cheapest node that sees the goal, among those close to it.
        int goal_idx = -1;
        double best = std::numeric_limits<double>::max();
        for (int idx : getNearbyNodeIndices(goal, step_size_)) {
            const double c = nodes_[idx].cost + (nodes_[idx].pos - goal).norm();
            if (c < best && space.segmentFree(nodes_[idx].pos, goal)) {
                best = c;
                goal_idx = idx;
            }
        }
        if (goal_idx == -1) return {};

        std::vector<Vector2> path{goal};
        for (int curr = goal_idx; curr != -1; curr = nodes_[curr].parent_index) {
            if (nodes_[curr].pos != goal) path.push_back(nodes_[curr].pos);
        }
        std::reverse(path.begin(), path.end());
        return path;
    }
}
