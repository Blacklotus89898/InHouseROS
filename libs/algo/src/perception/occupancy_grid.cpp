#include "ihrs/algo/perception/occupancy_grid.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>

namespace ihrs::algo::perception {

    namespace {
        constexpr double kLogOddsOccupied = 0.85;
        constexpr double kLogOddsFree = -0.4;
        constexpr double kLogOddsLimit = 10.0; // keeps cells able to change their mind
    }

    OccupancyGrid::OccupancyGrid(int w, int h, double res, Vector2 origin)
        : width_(std::max(w, 0)), height_(std::max(h, 0)), resolution_(res), origin_(origin) {
        log_odds_.resize(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_),
                         0.0);
    }

    OccupancyGrid::Cell OccupancyGrid::toCell(double x, double y) const {
        // floor, not a cast: -0.05 m is in cell -1, not cell 0. Clamped so that far
        // points cannot overflow an int; such cells are outside the grid anyway.
        const auto index = [this](double offset) {
            const double i = std::floor(offset / resolution_);
            constexpr double kFar = 1e9;
            return static_cast<int>(std::clamp(std::isnan(i) ? kFar : i, -kFar, kFar));
        };
        return {index(x - origin_.x()), index(y - origin_.y())};
    }

    bool OccupancyGrid::inside(Cell c) const {
        return c.x >= 0 && c.x < width_ && c.y >= 0 && c.y < height_;
    }

    void OccupancyGrid::add(Cell c, double amount) {
        if (!inside(c)) {
            return;
        }
        double& value = log_odds_[static_cast<std::size_t>(c.y) * width_ + c.x];
        value = std::clamp(value + amount, -kLogOddsLimit, kLogOddsLimit);
    }

    void OccupancyGrid::addAlongRay(Cell from, Cell to, bool hit) {
        // Bresenham's line: every cell between the two, then the end cell.
        const int dx = std::abs(to.x - from.x);
        const int dy = std::abs(to.y - from.y);
        const int sx = from.x < to.x ? 1 : -1;
        const int sy = from.y < to.y ? 1 : -1;
        int err = dx - dy;
        Cell c = from;
        while (c.x != to.x || c.y != to.y) {
            add(c, kLogOddsFree);
            const int e2 = 2 * err;
            if (e2 > -dy) { err -= dy; c.x += sx; }
            if (e2 < dx) { err += dx; c.y += sy; }
        }
        add(c, hit ? kLogOddsOccupied : kLogOddsFree);
    }

    bool OccupancyGrid::clip(Vector2& from, Vector2& to) const {
        // Liang-Barsky: keep the part of the segment inside the grid's rectangle.
        const Vector2 d = to - from;
        const double size[2] = {width_ * resolution_, height_ * resolution_};
        double t0 = 0.0;
        double t1 = 1.0;
        for (int axis = 0; axis < 2; ++axis) {
            const double low = origin_[axis] - from[axis];
            const double high = origin_[axis] + size[axis] - from[axis];
            if (d[axis] == 0.0) {
                if (low > 0.0 || high < 0.0) return false; // parallel and outside
                continue;
            }
            double ta = low / d[axis];
            double tb = high / d[axis];
            if (ta > tb) std::swap(ta, tb);
            t0 = std::max(t0, ta);
            t1 = std::min(t1, tb);
            if (t0 > t1) return false;
        }
        // Untouched ends stay exact, so that callers can tell whether one was cut.
        const Vector2 start = from;
        if (t0 > 0.0) from = start + t0 * d;
        if (t1 < 1.0) to = start + t1 * d;
        return true;
    }

    void OccupancyGrid::update(const Pose2D& pose, const std::vector<Vector2>& hits,
                               const std::vector<Vector2>& misses) {
        const auto ray = [&](const Vector2& point, bool hit) {
            Vector2 from = pose.position;
            Vector2 to = point;
            if (!from.allFinite() || !to.allFinite() || !clip(from, to)) {
                return;
            }
            // The hit counts only if the beam ended inside the grid, not at its edge.
            const bool ends_inside = to == point;
            addAlongRay(toCell(from.x(), from.y()), toCell(to.x(), to.y()), hit && ends_inside);
        };
        for (const auto& p : hits) ray(p, true);
        for (const auto& p : misses) ray(p, false);
    }

    bool OccupancyGrid::isOccupied(double x, double y) const {
        const Cell c = toCell(x, y);
        if (!inside(c)) return true;
        return log_odds_[static_cast<std::size_t>(c.y) * width_ + c.x] > 0.0;
    }

    double OccupancyGrid::probability(double x, double y) const {
        const Cell c = toCell(x, y);
        if (!inside(c)) return 0.5;
        return 1.0 - 1.0 / (1.0 + std::exp(log_odds_[static_cast<std::size_t>(c.y) * width_ + c.x]));
    }
}
