#include "ihrs/algo/planning/sampling_based/prm.hpp"
#include <algorithm>
#include <limits>
#include <queue>

namespace ihrs::algo::planning {

    PRM::PRM(int num_samples, double connection_radius, std::uint32_t seed)
        : num_samples_(num_samples), connection_radius_(connection_radius), random_(seed) {}

    void PRM::buildRoadmap(const Space& space) {
        space_ = space;
        nodes_.clear();
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        for (int i = 0; i < num_samples_; ++i) {
            const Vector2 p(space.min.x() + unit(random_) * (space.max.x() - space.min.x()),
                            space.min.y() + unit(random_) * (space.max.y() - space.min.y()));
            if (space.pointFree(p)) nodes_.push_back({static_cast<int>(nodes_.size()), p, {}});
        }
        for (std::size_t i = 0; i < nodes_.size(); ++i) {
            for (std::size_t j = i + 1; j < nodes_.size(); ++j) {
                if ((nodes_[i].pos - nodes_[j].pos).norm() <= connection_radius_ &&
                    space.segmentFree(nodes_[i].pos, nodes_[j].pos)) {
                    nodes_[i].neighbors.push_back(static_cast<int>(j));
                    nodes_[j].neighbors.push_back(static_cast<int>(i));
                }
            }
        }
    }

    std::vector<int> PRM::visibleNodes(Vector2 p) const {
        std::vector<int> out;
        for (const auto& n : nodes_) {
            if ((n.pos - p).norm() <= connection_radius_ && space_.segmentFree(p, n.pos)) {
                out.push_back(n.id);
            }
        }
        return out;
    }

    std::vector<Vector2> PRM::plan(Vector2 start, Vector2 goal) const {
        if (!space_.pointFree(start) || !space_.pointFree(goal)) return {};
        if ((goal - start).norm() <= connection_radius_ && space_.segmentFree(start, goal)) {
            return {start, goal};
        }
        // Dijkstra over the roadmap plus two extra nodes: start (n) and goal (n + 1).
        const int n = static_cast<int>(nodes_.size());
        const int s = n;
        const int g = n + 1;
        const auto pos = [&](int i) { return i == s ? start : i == g ? goal : nodes_[i].pos; };
        std::vector<std::vector<int>> extra(n + 2);
        extra[s] = visibleNodes(start);
        for (int i : visibleNodes(goal)) {
            extra[i].push_back(g);
        }

        std::vector<double> cost(n + 2, std::numeric_limits<double>::infinity());
        std::vector<int> came_from(n + 2, -1);
        using Item = std::pair<double, int>;
        std::priority_queue<Item, std::vector<Item>, std::greater<>> frontier;
        cost[s] = 0.0;
        frontier.push({0.0, s});
        while (!frontier.empty()) {
            const auto [c, current] = frontier.top();
            frontier.pop();
            if (current == g) break;
            if (c > cost[current]) continue; // stale entry
            const auto relax = [&](int next) {
                const double nc = cost[current] + (pos(current) - pos(next)).norm();
                if (nc < cost[next]) {
                    cost[next] = nc;
                    came_from[next] = current;
                    frontier.push({nc, next});
                }
            };
            if (current < n) {
                for (int next : nodes_[current].neighbors) relax(next);
            }
            for (int next : extra[current]) relax(next);
        }
        if (came_from[g] == -1) return {};
        std::vector<Vector2> path;
        for (int i = g; i != -1; i = came_from[i]) path.push_back(pos(i));
        std::reverse(path.begin(), path.end());
        return path;
    }
}
