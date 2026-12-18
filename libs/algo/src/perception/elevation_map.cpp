#include "ihrs/algo/perception/elevation_map.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace ihrs::algo::perception {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Standard deviation of a lidar point: a floor plus a share of the range.
constexpr double kSigmaFloor = 0.02;    // m
constexpr double kSigmaPerMetre = 0.01; // m per m of range

/// A point this many standard deviations away from the estimate is not averaged in.
constexpr double kGate = 3.0;

} // namespace

ElevationMap::ElevationMap(int width, int height, double resolution, Vector2 origin)
    : width_(width), height_(height), resolution_(resolution), origin_(std::move(origin)) {
    if (width <= 0 || height <= 0 || !(resolution > 0)) {
        throw std::invalid_argument("ElevationMap: width, height and resolution must be > 0");
    }
    const auto cells = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    heights_.assign(cells, kNaN);
    variances_.assign(cells, kNaN);
}

void ElevationMap::addPoints(const Vector3& sensor, const std::vector<Vector3>& points) {
    for (const Vector3& p : points) {
        if (!p.allFinite()) {
            continue;
        }
        const double range = (p - sensor).norm();
        if (!std::isfinite(range)) {
            continue; // the sensor position itself is unknown
        }
        int i = 0;
        int j = 0;
        if (!cellOf(p.x(), p.y(), i, j)) {
            continue;
        }
        const double sigma = kSigmaFloor + kSigmaPerMetre * range;
        add(j * width_ + i, p.z(), sigma * sigma);
    }
}

void ElevationMap::add(int index, double z, double point_variance) {
    const auto k = static_cast<std::size_t>(index);
    const double h = heights_[k];
    const double v = variances_[k];
    if (std::isnan(h)) {
        heights_[k] = z;
        variances_[k] = point_variance;
        return;
    }
    const double gate = kGate * std::sqrt(v + point_variance);
    if (z > h + gate) { // something stands there now: take it
        heights_[k] = z;
        variances_[k] = point_variance;
        return;
    }
    if (z < h - gate) { // noise, or ground seen past an edge: keep the estimate
        return;
    }
    heights_[k] = (point_variance * h + v * z) / (v + point_variance);
    variances_[k] = v * point_variance / (v + point_variance);
}

void ElevationMap::setHeights(const std::vector<double>& heights) {
    if (heights.size() != heights_.size()) {
        throw std::invalid_argument("ElevationMap::setHeights: expected width * height values");
    }
    for (std::size_t k = 0; k < heights.size(); ++k) {
        const bool known = std::isfinite(heights[k]);
        heights_[k] = known ? heights[k] : kNaN;
        variances_[k] = known ? 0.0 : kNaN;
    }
}

bool ElevationMap::cellOf(double x, double y, int& i, int& j) const {
    const double fx = std::floor((x - origin_.x()) / resolution_);
    const double fy = std::floor((y - origin_.y()) / resolution_);
    if (!(fx >= 0 && fy >= 0 && fx < width_ && fy < height_)) {
        return false;
    }
    i = static_cast<int>(fx);
    j = static_cast<int>(fy);
    return true;
}

bool ElevationMap::inside(int i, int j) const {
    return i >= 0 && j >= 0 && i < width_ && j < height_;
}

bool ElevationMap::isKnown(int i, int j) const {
    return inside(i, j) && !std::isnan(heights_[static_cast<std::size_t>(j * width_ + i)]);
}

double ElevationMap::height(int i, int j) const {
    return inside(i, j) ? heights_[static_cast<std::size_t>(j * width_ + i)] : kNaN;
}

double ElevationMap::variance(int i, int j) const {
    return inside(i, j) ? variances_[static_cast<std::size_t>(j * width_ + i)] : kNaN;
}

}
