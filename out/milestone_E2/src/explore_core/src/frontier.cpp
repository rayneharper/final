// Own work (E1): frontier detection, clustering (8-connected) and information
// gain placeholder. Uses explore::diagonal_ok / GridMap::is_free from the
// reused hw1/hw2 astar so reachability matches A* connectivity exactly.
#include "explore_core/frontier.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

#include "explore_core/astar.hpp"

namespace explore {
namespace {
// 8-neighbourhood offsets (row, col).
const int kDr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
const int kDc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
}  // namespace

std::vector<uint8_t> frontier_mask(const KnownMap& map) {
    const int rows = map.rows();
    const int cols = map.cols();
    std::vector<uint8_t> mask(static_cast<size_t>(rows) * static_cast<size_t>(cols), 0);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (map.state(r, c) != FREE) continue;
            bool adj_unknown = false;
            for (int k = 0; k < 8 && !adj_unknown; ++k) {
                const int nr = r + kDr[k];
                const int nc = c + kDc[k];
                if (!map.in_bounds(nr, nc)) continue;  // off-map is not unknown
                if (map.state(nr, nc) == UNKNOWN) adj_unknown = true;
            }
            if (adj_unknown) {
                mask[static_cast<size_t>(r) * static_cast<size_t>(cols) +
                     static_cast<size_t>(c)] = 1;
            }
        }
    }
    return mask;
}

bool reachable_mask(const KnownMap& map, std::pair<int, int> robot_rc,
                    std::vector<uint8_t>& out) {
    const int rows = map.rows();
    const int cols = map.cols();
    auto idx = [cols](int r, int c) {
        return static_cast<size_t>(r) * static_cast<size_t>(cols) + static_cast<size_t>(c);
    };
    out.assign(static_cast<size_t>(rows) * static_cast<size_t>(cols), 0);
    const GridMap& pg = map.plan_grid_map();
    const int sr = robot_rc.first;
    const int sc = robot_rc.second;
    if (!pg.is_free(sr, sc)) return false;

    std::queue<std::pair<int, int>> q;
    out[idx(sr, sc)] = 1;
    q.push({sr, sc});
    while (!q.empty()) {
        const std::pair<int, int> cur = q.front();
        q.pop();
        for (int k = 0; k < 8; ++k) {
            const int nr = cur.first + kDr[k];
            const int nc = cur.second + kDc[k];
            if (!pg.is_free(nr, nc)) continue;
            if (!diagonal_ok(pg, cur.first, cur.second, kDr[k], kDc[k])) continue;
            const size_t ni = idx(nr, nc);
            if (out[ni]) continue;
            out[ni] = 1;
            q.push({nr, nc});
        }
    }
    return true;
}

std::vector<FrontierCluster> detect_frontiers(const KnownMap& map,
                                              std::pair<int, int> robot_rc,
                                              int min_size, FrontierStats* stats) {
    const int rows = map.rows();
    const int cols = map.cols();
    const double res = map.resolution();
    auto idx = [cols](int r, int c) {
        return static_cast<size_t>(r) * static_cast<size_t>(cols) + static_cast<size_t>(c);
    };
    const size_t n = static_cast<size_t>(rows) * static_cast<size_t>(cols);

    FrontierStats st;
    const std::vector<uint8_t> mask = frontier_mask(map);
    std::vector<uint8_t> reach;
    reachable_mask(map, robot_rc, reach);

    std::vector<uint8_t> f_reach(n, 0);
    for (size_t i = 0; i < n; ++i) {
        if (!mask[i]) continue;
        ++st.frontier_cells_total;
        if (reach[i]) {
            f_reach[i] = 1;
        } else {
            ++st.frontier_cells_unreachable;
        }
    }

    std::vector<uint8_t> visited(n, 0);
    std::vector<FrontierCluster> clusters;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const size_t seed_i = idx(r, c);
            if (!f_reach[seed_i] || visited[seed_i]) continue;
            ++st.clusters_before_size_filter;

            std::vector<std::pair<int, int>> comp;
            std::queue<std::pair<int, int>> q;
            visited[seed_i] = 1;
            q.push({r, c});
            while (!q.empty()) {
                const std::pair<int, int> cur = q.front();
                q.pop();
                comp.push_back(cur);
                for (int k = 0; k < 8; ++k) {
                    const int nr = cur.first + kDr[k];
                    const int nc = cur.second + kDc[k];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    const size_t ni = idx(nr, nc);
                    if (!f_reach[ni] || visited[ni]) continue;
                    visited[ni] = 1;
                    q.push({nr, nc});
                }
            }
            std::sort(comp.begin(), comp.end());
            if (static_cast<int>(comp.size()) < min_size) {
                ++st.dropped_small;
                continue;
            }

            FrontierCluster cl;
            cl.id = static_cast<int>(clusters.size());
            cl.cells = comp;
            double sx = 0.0, sy = 0.0;
            for (const auto& rc : comp) {
                sx += (rc.second + 0.5) * res;
                sy += (rc.first + 0.5) * res;
            }
            cl.centroid_x = sx / static_cast<double>(comp.size());
            cl.centroid_y = sy / static_cast<double>(comp.size());
            double best_d2 = std::numeric_limits<double>::infinity();
            for (const auto& rc : comp) {
                const double x = (rc.second + 0.5) * res;
                const double y = (rc.first + 0.5) * res;
                const double dx = x - cl.centroid_x;
                const double dy = y - cl.centroid_y;
                const double d2 = dx * dx + dy * dy;
                if (d2 < best_d2) {  // row-major order -> deterministic ties
                    best_d2 = d2;
                    cl.rep_cell = rc;
                    cl.rep_x = x;
                    cl.rep_y = y;
                }
            }
            clusters.push_back(cl);
        }
    }
    st.kept = static_cast<int>(clusters.size());
    if (stats) *stats = st;
    return clusters;
}

long information_gain(const KnownMap& map, double x, double y, double range_m) {
    const int rows = map.rows();
    const int cols = map.cols();
    const double res = map.resolution();
    const int c0 = std::max(0, static_cast<int>(std::floor((x - range_m) / res)));
    const int c1 = std::min(cols - 1, static_cast<int>(std::floor((x + range_m) / res)));
    const int r0 = std::max(0, static_cast<int>(std::floor((y - range_m) / res)));
    const int r1 = std::min(rows - 1, static_cast<int>(std::floor((y + range_m) / res)));
    const double r2 = range_m * range_m + 1e-9;
    long n = 0;
    for (int r = r0; r <= r1; ++r) {
        for (int c = c0; c <= c1; ++c) {
            if (map.state(r, c) != UNKNOWN) continue;
            const double dx = (c + 0.5) * res - x;
            const double dy = (r + 0.5) * res - y;
            if (dx * dx + dy * dy <= r2) ++n;
        }
    }
    return n;
}

}  // namespace explore
