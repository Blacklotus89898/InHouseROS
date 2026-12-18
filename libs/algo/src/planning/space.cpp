#include "ihrs/algo/planning/space.hpp"
#include <cmath>
#include <utility>

namespace ihrs::algo::planning {

    bool Space::segmentFree(const Vector2& a, const Vector2& b) const {
        const double length = (b - a).norm();
        if (!std::isfinite(length)) return false;
        const int steps = std::max(1, static_cast<int>(std::ceil(length / resolution)));
        for (int i = 0; i <= steps; ++i) {
            if (!pointFree(a + (b - a) * (static_cast<double>(i) / steps))) return false;
        }
        return true;
    }

    std::function<bool(const Vector2&)> outsideCircles(std::vector<Vector2> centers,
                                                       double radius) {
        return [centers = std::move(centers), radius](const Vector2& p) {
            for (const auto& c : centers) {
                if ((p - c).squaredNorm() < radius * radius) return false;
            }
            return true;
        };
    }

    double pathLength(const std::vector<Vector2>& path) {
        double total = 0.0;
        for (std::size_t i = 1; i < path.size(); ++i) total += (path[i] - path[i - 1]).norm();
        return total;
    }

}
