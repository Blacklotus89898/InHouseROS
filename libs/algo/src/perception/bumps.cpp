#include "ihrs/algo/perception/bumps.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace ihrs::algo::perception {

    std::vector<Bump> findBumps(const ElevationMap& map, const BumpParams& params) {
        const int width = map.getWidth();
        const int height = map.getHeight();
        const double res = map.getResolution();
        const Vector2& origin = map.getOrigin();

        // The ring, as cell offsets.
        std::vector<std::pair<int, int>> ring;
        const int reach = static_cast<int>(std::ceil(params.ring_radius / res));
        const double inner = params.ring_radius - 2 * res;
        for (int dj = -reach; dj <= reach; ++dj) {
            for (int di = -reach; di <= reach; ++di) {
                const double d = std::hypot(di, dj) * res;
                if (d >= inner && d <= params.ring_radius) {
                    ring.emplace_back(di, dj);
                }
            }
        }

        std::vector<char> raised(static_cast<std::size_t>(width) * height, 0);
        std::vector<double> around;
        for (int j = 0; j < height; ++j) {
            for (int i = 0; i < width; ++i) {
                if (!map.isKnown(i, j)) {
                    continue;
                }
                around.clear();
                for (const auto& [di, dj] : ring) {
                    const int a = i + di;
                    const int b = j + dj;
                    if (a >= 0 && b >= 0 && a < width && b < height && map.isKnown(a, b)) {
                        around.push_back(map.height(a, b));
                    }
                }
                if (static_cast<int>(around.size()) < params.min_ring_cells) {
                    continue;
                }
                const auto mid = around.begin() + static_cast<long>(around.size() / 2);
                std::nth_element(around.begin(), mid, around.end());
                raised[static_cast<std::size_t>(j) * width + i] =
                    map.height(i, j) - *mid > params.min_rise ? 1 : 0;
            }
        }

        // Group raised cells, 8 ways, and measure each group.
        std::vector<Bump> bumps;
        std::vector<std::pair<int, int>> stack;
        std::vector<std::pair<int, int>> group;
        const auto centre = [&](int i, int j) {
            return Vector2(origin.x() + (i + 0.5) * res, origin.y() + (j + 0.5) * res);
        };
        for (int j = 0; j < height; ++j) {
            for (int i = 0; i < width; ++i) {
                if (raised[static_cast<std::size_t>(j) * width + i] == 0) {
                    continue;
                }
                group.clear();
                stack.assign(1, {i, j});
                raised[static_cast<std::size_t>(j) * width + i] = 0;
                while (!stack.empty()) {
                    const auto [a, b] = stack.back();
                    stack.pop_back();
                    group.emplace_back(a, b);
                    for (int db = -1; db <= 1; ++db) {
                        for (int da = -1; da <= 1; ++da) {
                            const int x = a + da;
                            const int y = b + db;
                            if (x >= 0 && y >= 0 && x < width && y < height &&
                                raised[static_cast<std::size_t>(y) * width + x] != 0) {
                                raised[static_cast<std::size_t>(y) * width + x] = 0;
                                stack.emplace_back(x, y);
                            }
                        }
                    }
                }
                double across = 0;
                std::pair<int, int> top = group.front();
                for (std::size_t p = 0; p < group.size(); ++p) {
                    const auto [a, b] = group[p];
                    if (map.height(a, b) > map.height(top.first, top.second)) {
                        top = group[p];
                    }
                    for (std::size_t q = p + 1; q < group.size(); ++q) {
                        across = std::max(across, (centre(a, b) - centre(group[q].first,
                                                                          group[q].second))
                                                      .norm());
                    }
                }
                const double size = across + res;
                if (size > params.max_size) {
                    continue;
                }
                const Vector2 c = centre(top.first, top.second);
                bumps.push_back({Vector3(c.x(), c.y(), map.height(top.first, top.second)), size,
                                 static_cast<int>(group.size())});
            }
        }
        std::sort(bumps.begin(), bumps.end(), [](const Bump& a, const Bump& b) {
            return a.top.x() != b.top.x() ? a.top.x() < b.top.x() : a.top.y() < b.top.y();
        });
        return bumps;
    }

} // namespace ihrs::algo::perception
