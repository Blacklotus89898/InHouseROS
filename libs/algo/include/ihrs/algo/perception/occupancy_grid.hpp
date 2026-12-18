#pragma once
#include <vector>
#include "ihrs/algo/common/types.hpp"

namespace ihrs::algo::perception {

    /// A 2D map of how likely each cell is to hold an obstacle, built from range scans.
    ///
    /// Each cell keeps log-odds: 0 is unknown (p = 0.5), positive is likely occupied.
    /// Cell (0, 0) covers [origin, origin + resolution) in x and y.
    class OccupancyGrid {
    public:
        /// `resolution`: metres per cell. `origin`: world position of the grid's corner.
        OccupancyGrid(int width, int height, double resolution,
                      Vector2 origin = Vector2(0.0, 0.0));

        /// Adds one scan taken at `robot_pose`. Cells from the robot to each point of
        /// `hits` become more likely free and the hit cell more likely occupied. Beams
        /// that reached their maximum range without a hit go in `misses`: they only
        /// clear cells. Points outside the grid are fine; only cells inside change.
        void update(const Pose2D& robot_pose, const std::vector<Vector2>& hits,
                    const std::vector<Vector2>& misses = {});

        /// Whether the cell at a world position is more likely occupied than not.
        /// Outside the grid counts as occupied, so planners keep off it.
        bool isOccupied(double x, double y) const;

        /// Probability that the cell at a world position is occupied; 0.5 if unknown
        /// or outside the grid.
        double probability(double x, double y) const;

        // Getters for visualization
        int getWidth() const { return width_; }
        int getHeight() const { return height_; }
        double getResolution() const { return resolution_; }
        const Vector2& getOrigin() const { return origin_; }
        /// Log-odds, row by row: cell (x, y) is at y * width + x.
        const std::vector<double>& getData() const { return log_odds_; }

    private:
        struct Cell { int x, y; };

        Cell toCell(double x, double y) const;
        bool inside(Cell c) const;
        /// Cuts the segment to the grid's rectangle; false if none of it is inside.
        bool clip(Vector2& from, Vector2& to) const;
        void addAlongRay(Cell from, Cell to, bool hit);
        void add(Cell c, double amount);

        int width_;
        int height_;
        double resolution_;
        Vector2 origin_;

        // We store Log-Odds instead of raw 0.0-1.0 probability
        // LogOdds = log(p / (1-p))
        std::vector<double> log_odds_;
    };

}
