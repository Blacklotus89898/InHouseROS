#include "ihrs/algo/planning/sampling_based/rrt.hpp"
#include <algorithm>
#include <limits>

namespace ihrs::algo::planning {

    RRT::RRT(double step_size, int max_iter, double goal_bias, std::uint32_t seed)
        : step_size_(step_size), max_iter_(max_iter), goal_bias_(goal_bias), random_(seed) {}

    int RRT::getNearestNodeIndex(Vector2 point) const {
        int min_idx = 0;
        double min_dist = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i < nodes_.size(); ++i) {
            const double d = (nodes_[i].pos - point).squaredNorm();
            if (d < min_dist) {
                min_dist = d;
                min_idx = static_cast<int>(i);
            }
        }
        return min_idx;
    }

    Vector2 RRT::sample() {
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        if (unit(random_) < goal_bias_) return goal_;
        return Vector2(space_.min.x() + unit(random_) * (space_.max.x() - space_.min.x()),
                       space_.min.y() + unit(random_) * (space_.max.y() - space_.min.y()));
    }

    void RRT::reset(const Space& space, Vector2 start, Vector2 goal) {
        space_ = space;
        start_ = start;
        goal_ = goal;
        nodes_.clear();
        nodes_.push_back({start, -1});
        goal_reached_ = false;
        valid_ = space_.pointFree(start) && space_.pointFree(goal);
    }

    bool RRT::step() {
        if (goal_reached_ || !valid_) return goal_reached_;

        // 1. Random Sample, 2. Find Nearest
        const Vector2 target = sample();
        const int nearest_idx = getNearestNodeIndex(target);
        const Vector2 nearest_pos = nodes_[nearest_idx].pos;

        // 3. Steer: at most step_size towards the sample
        Vector2 diff = target - nearest_pos;
        const double dist = diff.norm();
        if (dist < 1e-12) return false;
        const Vector2 new_pos = dist > step_size_ ? nearest_pos + diff * (step_size_ / dist) : target;

        // 4. Collision Check, along the whole branch
        if (!space_.segmentFree(nearest_pos, new_pos)) return false;
        nodes_.push_back({new_pos, nearest_idx});

        // 5. Check Goal: close, and in sight
        if ((new_pos - goal_).norm() <= step_size_ && space_.segmentFree(new_pos, goal_)) {
            goal_reached_ = true;
        }
        return goal_reached_;
    }

    std::vector<Vector2> RRT::getPath() const {
        if (!goal_reached_) return {};
        std::vector<Vector2> path;
        if (nodes_.back().pos != goal_) path.push_back(goal_);
        for (int curr = static_cast<int>(nodes_.size()) - 1; curr != -1;
             curr = nodes_[curr].parent_index) {
            path.push_back(nodes_[curr].pos);
        }
        std::reverse(path.begin(), path.end());
        return path;
    }

    std::vector<Vector2> RRT::plan(const Space& space, Vector2 start, Vector2 goal) {
        reset(space, start, goal);
        if (valid_ && space_.segmentFree(start, goal)) { // in sight already
            goal_reached_ = true;
            return {start, goal};
        }
        for (int i = 0; i < max_iter_ && valid_; ++i) {
            if (step()) return getPath();
        }
        return {};
    }
}
