#pragma once
#include <vector>
#include "ihrs/algo/common/types.hpp"

namespace ihrs::algo::perception {

    /// A 2.5D map of the ground: one height per cell, built from 3D points.
    ///
    /// Each cell keeps a height estimate, its variance and whether it was seen. A new point
    /// is averaged in, weighted by how sure each side is (a far point counts less). A point
    /// clearly above the estimate replaces it, so that a rock is not averaged away; one
    /// clearly below is dropped as noise. Overhangs cannot be represented.
    /// Cell (0, 0) covers [origin, origin + resolution) in x and y; cells are row-major.
    class ElevationMap {
    public:
        /// Throws std::invalid_argument if width, height or resolution is not positive.
        ElevationMap(int width, int height, double resolution,
                     Vector2 origin = Vector2(0.0, 0.0));

        /// Adds points in the world frame, seen from `sensor`. Points outside the grid and
        /// points with a non-finite coordinate are ignored.
        void addPoints(const Vector3& sensor, const std::vector<Vector3>& points);

        /// Replaces every cell with a known height field, row by row (width * height
        /// values). A non-finite value marks the cell unknown. Throws
        /// std::invalid_argument on a wrong size.
        void setHeights(const std::vector<double>& heights);

        /// The cell holding a world position; false if it is outside the grid.
        bool cellOf(double x, double y, int& i, int& j) const;

        /// Whether the cell was seen; false outside the grid.
        bool isKnown(int i, int j) const;
        /// Height in metres; NaN if unknown or outside the grid.
        double height(int i, int j) const;
        /// Variance of the height in m²; NaN if unknown or outside the grid.
        double variance(int i, int j) const;

        int getWidth() const { return width_; }
        int getHeight() const { return height_; }
        double getResolution() const { return resolution_; }
        const Vector2& getOrigin() const { return origin_; }
        /// Heights, row by row: cell (i, j) is at j * width + i. NaN where unknown.
        const std::vector<double>& getHeights() const { return heights_; }

    private:
        bool inside(int i, int j) const;
        void add(int index, double z, double point_variance);

        int width_;
        int height_;
        double resolution_;
        Vector2 origin_;
        std::vector<double> heights_;   // NaN: unknown
        std::vector<double> variances_; // NaN: unknown
    };

}
