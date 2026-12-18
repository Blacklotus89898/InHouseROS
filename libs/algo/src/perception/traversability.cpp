#include "ihrs/algo/perception/traversability.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <limits>

namespace ihrs::algo::perception {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kSlopeWeight = 0.7;
constexpr double kStepWeight = 0.3;

/// Slope of the plane through the known cells within `reach` cells of (i, j) (and within
/// `radius` metres), or NaN if they do not pin a plane down.
double slope_at(const ElevationMap& map, int i, int j, int reach, double radius) {
    const double r = map.getResolution();
    std::vector<Eigen::Vector3d> rows;
    std::vector<double> z;
    for (int dj = -reach; dj <= reach; ++dj) {
        for (int di = -reach; di <= reach; ++di) {
            const double dx = di * r;
            const double dy = dj * r;
            if (dx * dx + dy * dy > radius * radius + 1e-12 || !map.isKnown(i + di, j + dj)) {
                continue;
            }
            rows.emplace_back(dx, dy, 1.0); // centred on (i, j) to keep the fit well scaled
            z.push_back(map.height(i + di, j + dj));
        }
    }
    if (rows.size() < 3) {
        return kNaN;
    }
    Eigen::MatrixXd a(static_cast<Eigen::Index>(rows.size()), 3);
    Eigen::VectorXd b(static_cast<Eigen::Index>(rows.size()));
    for (std::size_t k = 0; k < rows.size(); ++k) {
        a.row(static_cast<Eigen::Index>(k)) = rows[k].transpose();
        b(static_cast<Eigen::Index>(k)) = z[k];
    }
    const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(a);
    if (qr.rank() < 3) {
        return kNaN; // all in a line: the tilt across it is unknown
    }
    const Eigen::Vector3d plane = qr.solve(b);
    return std::atan(std::hypot(plane.x(), plane.y()));
}

/// Largest height difference to a known 8-neighbour; 0 if there is none.
double step_at(const ElevationMap& map, int i, int j) {
    double step = 0;
    for (int dj = -1; dj <= 1; ++dj) {
        for (int di = -1; di <= 1; ++di) {
            if ((di != 0 || dj != 0) && map.isKnown(i + di, j + dj)) {
                step = std::max(step, std::abs(map.height(i, j) - map.height(i + di, j + dj)));
            }
        }
    }
    return step;
}

} // namespace

TraversabilityMap traversability(const ElevationMap& map, const TraversabilityParams& params) {
    TraversabilityMap t;
    t.width = map.getWidth();
    t.height = map.getHeight();
    t.resolution = map.getResolution();
    t.origin = map.getOrigin();
    const auto cells = static_cast<std::size_t>(t.width) * static_cast<std::size_t>(t.height);
    t.slope.assign(cells, kNaN);
    t.step.assign(cells, kNaN);
    t.cost.assign(cells, kNaN);
    t.blocked.assign(cells, 0);

    const int reach = static_cast<int>(std::floor(params.footprint_radius / t.resolution));
    for (int j = 0; j < t.height; ++j) {
        for (int i = 0; i < t.width; ++i) {
            if (!map.isKnown(i, j)) {
                continue;
            }
            const double slope = slope_at(map, i, j, reach, params.footprint_radius);
            if (std::isnan(slope)) {
                continue;
            }
            const double step = step_at(map, i, j);
            const auto k = static_cast<std::size_t>(j * t.width + i);
            const bool blocked = slope > params.max_slope || step > params.max_step;
            t.slope[k] = slope;
            t.step[k] = step;
            t.blocked[k] = blocked ? 1 : 0;
            t.cost[k] = blocked ? 1.0
                                : std::min(1.0, kSlopeWeight * slope / params.max_slope +
                                                    kStepWeight * step / params.max_step);
        }
    }
    return t;
}

}
