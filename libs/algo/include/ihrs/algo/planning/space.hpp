#pragma once
#include <functional>
#include <vector>
#include "ihrs/algo/common/types.hpp"

namespace ihrs::algo::planning {

    /// Where a 2D planner may go: a rectangle, a test for single points, and how finely
    /// to test the straight lines between them.
    struct Space {
        Vector2 min = Vector2(0.0, 0.0);
        Vector2 max = Vector2(1.0, 1.0);
        /// True if the robot may be at this point (obstacles already grown by its size).
        std::function<bool(const Vector2&)> is_free = [](const Vector2&) { return true; };
        /// Largest gap between the points tested along a segment; keep it below the
        /// thinnest obstacle.
        double resolution = 0.01;

        bool contains(const Vector2& p) const {
            return p.x() >= min.x() && p.x() <= max.x() && p.y() >= min.y() && p.y() <= max.y();
        }

        /// Inside the rectangle and free.
        bool pointFree(const Vector2& p) const { return contains(p) && is_free(p); }

        /// Every point of the segment, tested every `resolution`, both ends included.
        bool segmentFree(const Vector2& a, const Vector2& b) const;
    };

    /// Free unless within `radius` of one of `centers`: obstacles as discs.
    std::function<bool(const Vector2&)> outsideCircles(std::vector<Vector2> centers,
                                                       double radius);

    /// Sum of the lengths of the segments of a path.
    double pathLength(const std::vector<Vector2>& path);

}
