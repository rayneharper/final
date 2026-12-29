#include "explore_core/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "explore_core/map_generator.hpp"

namespace explore {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kWallWidth = 20.0;
constexpr double kWallHeight = 10.0;
constexpr double kResolution = 0.2;
constexpr double kInflateRadius = 0.4;
// Start point from hw1; the end point is only a generator by-product (hw1 maps
// require a valid A* path), never exposed to the planner.
constexpr double kStartX = 1.5;
constexpr double kStartY = 1.5;
constexpr double kGenEndX = 18.5;
constexpr double kGenEndY = 8.5;
}  // namespace

Simulator::Simulator(int seed, double target_density, const SensorConfig& sensor)
    : sensor_(sensor) {
    MapInfo mi;
    GridMap gm = generate_valid_map(
        kWallWidth, kWallHeight, kResolution, seed, kStartX, kStartY, kGenEndX, kGenEndY,
        target_density, /*min_detour=*/1.0, /*require_blocked=*/true, /*max_attempts=*/100,
        /*min_side=*/0.6, /*max_side=*/1.8, /*min_gap=*/1.6, /*clear_radius=*/2.0,
        /*inflate_radius=*/kInflateRadius, /*max_tries=*/8000, &mi);

    rows_ = gm.rows;
    cols_ = gm.cols;
    resolution_ = gm.resolution;
    truth_occ_ = gm.grid;  // raw obstacle layer only
    info_.seed = seed;
    info_.target_density = target_density;
    info_.actual_density = mi.actual_density;
    info_.attempt = mi.attempt;
    info_.num_rects = mi.num_rects;
}

Simulator Simulator::from_truth(const GridMap& truth, const SensorConfig& sensor) {
    Simulator s;
    s.rows_ = truth.rows;
    s.cols_ = truth.cols;
    s.resolution_ = truth.resolution;
    s.truth_occ_ = truth.grid;  // raw obstacle layer only
    s.sensor_ = sensor;
    s.info_ = SimMapInfo{};
    return s;
}

bool Simulator::truth_occupied(int row, int col) const {
    return in_bounds(row, col) && truth_occ_[idx(row, col)] == 1;
}

std::pair<int, int> Simulator::traverse_dda(double x, double y, double theta,
                                            KnownMap* map) const {
    const double res = resolution_;
    const double dx = std::cos(theta);
    const double dy = std::sin(theta);
    int c = static_cast<int>(std::floor(x / res));
    int r = static_cast<int>(std::floor(y / res));

    const double inf = std::numeric_limits<double>::infinity();
    const int step_c = (dx > 0.0) ? 1 : ((dx < 0.0) ? -1 : 0);
    const int step_r = (dy > 0.0) ? 1 : ((dy < 0.0) ? -1 : 0);

    double t_max_c = inf, t_delta_c = inf;
    if (step_c != 0) {
        t_max_c = (step_c > 0) ? ((c + 1) * res - x) / dx : (c * res - x) / dx;
        t_delta_c = res / std::abs(dx);
    }
    double t_max_r = inf, t_delta_r = inf;
    if (step_r != 0) {
        t_max_r = (step_r > 0) ? ((r + 1) * res - y) / dy : (r * res - y) / dy;
        t_delta_r = res / std::abs(dy);
    }

    while (true) {
        if (!in_bounds(r, c)) return {-1, -1};
        if (truth_occupied(r, c)) {
            if (map) map->mark_occupied(r, c);
            return {r, c};
        }
        if (map) map->mark_free(r, c);

        // Pick the next cell. Stop if its entry distance exceeds the range.
        bool tie = false;
        if (std::isfinite(t_max_c) && std::isfinite(t_max_r)) {
            const double mn = std::min(t_max_c, t_max_r);
            tie = std::abs(t_max_c - t_max_r) <= 1e-9 * std::max(1.0, mn);
        }

        if (tie) {
            const double t_next = std::min(t_max_c, t_max_r);
            if (t_next > sensor_.range) return {-1, -1};
            // Ray passes through/near a grid corner. Conservative handling:
            // if either side cell sharing the corner is an obstacle, treat it
            // as the first hit and stop (never cut through the corner).
            const int r1 = r + step_r, c1 = c;
            const int r2 = r, c2 = c + step_c;
            if (truth_occupied(r1, c1)) {
                if (map) map->mark_occupied(r1, c1);
                return {r1, c1};
            }
            if (truth_occupied(r2, c2)) {
                if (map) map->mark_occupied(r2, c2);
                return {r2, c2};
            }
            t_max_c += t_delta_c;
            t_max_r += t_delta_r;
            r += step_r;
            c += step_c;
        } else if (t_max_c < t_max_r) {
            if (t_max_c > sensor_.range) return {-1, -1};
            t_max_c += t_delta_c;
            c += step_c;
        } else {
            if (t_max_r > sensor_.range) return {-1, -1};
            t_max_r += t_delta_r;
            r += step_r;
        }
    }
}

std::pair<int, int> Simulator::traverse_dense(double x, double y, double theta,
                                              KnownMap* map) const {
    const double res = resolution_;
    const double step = res / 200.0;
    const double dx = std::cos(theta);
    const double dy = std::sin(theta);
    const int n = static_cast<int>(std::floor(sensor_.range / step));
    int last_r = -1, last_c = -1;
    for (int k = 0; k <= n; ++k) {
        const double s = static_cast<double>(k) * step;
        const int r = static_cast<int>(std::floor((y + s * dy) / res));
        const int c = static_cast<int>(std::floor((x + s * dx) / res));
        if (r == last_r && c == last_c) continue;
        last_r = r;
        last_c = c;
        if (!in_bounds(r, c)) return {-1, -1};
        if (truth_occupied(r, c)) {
            if (map) map->mark_occupied(r, c);
            return {r, c};
        }
        if (map) map->mark_free(r, c);
    }
    return {-1, -1};
}

void Simulator::scan(double x, double y, KnownMap& map) const {
    if (map.rows() != rows_ || map.cols() != cols_ ||
        std::abs(map.resolution() - resolution_) > 1e-12) {
        throw std::invalid_argument("Simulator::scan: KnownMap size/resolution mismatch");
    }
    const double dtheta = 2.0 * kPi / static_cast<double>(sensor_.num_rays);
    for (int i = 0; i < sensor_.num_rays; ++i) {
        traverse_dda(x, y, static_cast<double>(i) * dtheta, &map);
    }
}

long Simulator::known_free_on_truth_obstacle(const KnownMap& map) const {
    long bad = 0;
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            if (map.state(r, c) == FREE && truth_occupied(r, c)) ++bad;
        }
    }
    return bad;
}

long Simulator::known_occupied_on_truth_free(const KnownMap& map) const {
    long bad = 0;
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            if (map.state(r, c) == OCCUPIED && !truth_occupied(r, c)) ++bad;
        }
    }
    return bad;
}

long Simulator::truth_occupied_count() const {
    long n = 0;
    for (int8_t v : truth_occ_) n += (v == 1) ? 1 : 0;
    return n;
}

std::pair<int, int> Simulator::first_obstacle_dda(double x, double y, double theta) const {
    return traverse_dda(x, y, theta, nullptr);
}

namespace {
// Plain 8-connected flood fill over a boolean free mask from (sr, sc); returns
// the reachable mask and its cell count.
std::vector<uint8_t> flood8(const std::vector<uint8_t>& free_mask, int rows, int cols,
                            int sr, int sc, long* count) {
    std::vector<uint8_t> reach(static_cast<size_t>(rows) * static_cast<size_t>(cols), 0);
    long n = 0;
    if (sr < 0 || sr >= rows || sc < 0 || sc >= cols) {
        if (count) *count = 0;
        return reach;
    }
    auto idx = [cols](int r, int c) {
        return static_cast<size_t>(r) * static_cast<size_t>(cols) + static_cast<size_t>(c);
    };
    if (!free_mask[idx(sr, sc)]) {
        if (count) *count = 0;
        return reach;
    }
    std::vector<std::pair<int, int>> stack;
    reach[idx(sr, sc)] = 1;
    stack.push_back({sr, sc});
    while (!stack.empty()) {
        const auto cur = stack.back();
        stack.pop_back();
        ++n;
        for (int dr = -1; dr <= 1; ++dr) {
            for (int dc = -1; dc <= 1; ++dc) {
                if (dr == 0 && dc == 0) continue;
                const int nr = cur.first + dr, nc = cur.second + dc;
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                const size_t ni = idx(nr, nc);
                if (reach[ni] || !free_mask[ni]) continue;
                reach[ni] = 1;
                stack.push_back({nr, nc});
            }
        }
    }
    if (count) *count = n;
    return reach;
}
}  // namespace

CoverageCounts Simulator::coverage_counts(const KnownMap& map, double start_x,
                                          double start_y) const {
    CoverageCounts cc;
    cc.known_free = map.count(FREE);
    const size_t n = static_cast<size_t>(rows_) * static_cast<size_t>(cols_);
    const int sr = static_cast<int>(std::floor(start_y / resolution_));
    const int sc = static_cast<int>(std::floor(start_x / resolution_));

    std::vector<uint8_t> free_uninf(n, 0);
    for (size_t i = 0; i < n; ++i) free_uninf[i] = (truth_occ_[i] == 0) ? 1 : 0;
    long cnt_uninf = 0;
    const std::vector<uint8_t> reach_uninf = flood8(free_uninf, rows_, cols_, sr, sc, &cnt_uninf);
    cc.denom_uninflated = cnt_uninf;

    // Truth obstacles dilated by the map's inflation radius (disk, same as hw1).
    GridMap tmp;
    tmp.rows = rows_;
    tmp.cols = cols_;
    tmp.resolution = resolution_;
    tmp.width = cols_ * resolution_;
    tmp.height = rows_ * resolution_;
    tmp.grid = truth_occ_;
    const std::vector<int8_t> dilated = tmp.inflated_copy(map.inflate_cells());

    std::vector<uint8_t> free_infl(n, 0);
    for (size_t i = 0; i < n; ++i) free_infl[i] = (dilated[i] == 0) ? 1 : 0;
    long cnt_infl = 0;
    const std::vector<uint8_t> reach_infl = flood8(free_infl, rows_, cols_, sr, sc, &cnt_infl);
    cc.denom_inflated = cnt_infl;

    long aux = 0;
    for (size_t i = 0; i < n; ++i) {
        if (reach_infl[i] && map.state(static_cast<int>(i / cols_), static_cast<int>(i % cols_)) ==
                                 FREE) {
            ++aux;
        }
    }
    cc.known_free_aux = aux;
    (void)reach_uninf;
    return cc;
}

bool Simulator::truth_occupied_at(double x, double y) const {
    const int c = static_cast<int>(std::floor(x / resolution_));
    const int r = static_cast<int>(std::floor(y / resolution_));
    if (r < 0 || r >= rows_ || c < 0 || c >= cols_) return true;
    return truth_occ_[idx(r, c)] == 1;
}

double Simulator::min_distance_to_truth_obstacle(double x, double y) const {
    double best = std::numeric_limits<double>::infinity();
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            if (truth_occ_[idx(r, c)] != 1) continue;
            const double x0 = c * resolution_, x1 = (c + 1) * resolution_;
            const double y0 = r * resolution_, y1 = (r + 1) * resolution_;
            const double dx = (x < x0) ? (x0 - x) : ((x > x1) ? (x - x1) : 0.0);
            const double dy = (y < y0) ? (y0 - y) : ((y > y1) ? (y - y1) : 0.0);
            const double d = std::hypot(dx, dy);
            if (d < best) best = d;
        }
    }
    return best;
}

Simulator::TrajTruthStats Simulator::trajectory_truth_stats(
    const std::vector<std::pair<double, double>>& points) const {
    TrajTruthStats st;
    for (const auto& pt : points) {
        if (truth_occupied_at(pt.first, pt.second)) ++st.collision_samples;
        const double d = min_distance_to_truth_obstacle(pt.first, pt.second);
        if (d < st.min_clearance) st.min_clearance = d;
    }
    return st;
}

std::pair<int, int> Simulator::first_obstacle_dense(double x, double y, double theta) const {
    return traverse_dense(x, y, theta, nullptr);
}

// E5 plotting helper: boundary edges of the truth obstacles (evaluation only).
std::vector<std::array<double, 4>> Simulator::truth_obstacle_outline() const {
    std::vector<std::array<double, 4>> segs;
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            if (!truth_occupied(r, c)) continue;
            const double x0 = c * resolution_;
            const double x1 = x0 + resolution_;
            const double y0 = r * resolution_;
            const double y1 = y0 + resolution_;
            if (!in_bounds(r + 1, c) || !truth_occupied(r + 1, c)) {
                segs.push_back({x0, y0, x1, y0});
            }
            if (!in_bounds(r - 1, c) || !truth_occupied(r - 1, c)) {
                segs.push_back({x0, y1, x1, y1});
            }
            if (!in_bounds(r, c - 1) || !truth_occupied(r, c - 1)) {
                segs.push_back({x0, y0, x0, y1});
            }
            if (!in_bounds(r, c + 1) || !truth_occupied(r, c + 1)) {
                segs.push_back({x1, y0, x1, y1});
            }
        }
    }
    return segs;
}

}  // namespace explore
