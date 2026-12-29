#include "explore_core/map_generator.hpp"
// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/src/map_generator.cpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "explore_core/astar.hpp"
#include "explore_core/random_state.hpp"

namespace explore {

namespace {

double point_rect_dist(double px, double py, const Rect& r) {
    double dx = std::max({static_cast<double>(r.c0) - px, 0.0, px - static_cast<double>(r.c1)});
    double dy = std::max({static_cast<double>(r.r0) - py, 0.0, py - static_cast<double>(r.r1)});
    return std::hypot(dx, dy);
}

double rect_rect_dist(const Rect& a, const Rect& b) {
    double dx = std::max({static_cast<double>(a.c0) - b.c1, static_cast<double>(b.c0) - a.c1, 0.0});
    double dy = std::max({static_cast<double>(a.r0) - b.r1, static_cast<double>(b.r0) - a.r1, 0.0});
    return std::hypot(dx, dy);
}

}  // namespace

GridMap generate_forest_map(double width, double height, double resolution, int seed,
                            double start_x, double start_y, double end_x, double end_y,
                            double target_density, double min_side, double max_side,
                            double min_gap, double clear_radius, double inflate_radius,
                            int max_tries, int* tries_out) {
    GridMap gm(width, height, resolution);
    RandomState rng(static_cast<uint32_t>(seed));

    const int smin = std::max(1, static_cast<int>(std::nearbyint(min_side / resolution)));
    const int smax = std::max(smin, static_cast<int>(std::nearbyint(max_side / resolution)));
    const double gap = min_gap / resolution;
    const double clear = clear_radius / resolution;
    const double spx = start_x / resolution, spy = start_y / resolution;
    const double epx = end_x / resolution, epy = end_y / resolution;

    int tries = 0;
    while (tries < max_tries && gm.mean() < target_density) {
        ++tries;
        int w = rng.randint(smin, smax + 1);
        int h = rng.randint(smin, smax + 1);
        int c0 = rng.randint(0, gm.cols - w + 1);
        int r0 = rng.randint(0, gm.rows - h + 1);
        Rect rect{c0, r0, c0 + w, r0 + h};

        if (point_rect_dist(spx, spy, rect) < clear || point_rect_dist(epx, epy, rect) < clear) {
            continue;
        }
        bool overlaps = false;
        for (const Rect& s : gm.rects) {
            if (rect_rect_dist(rect, s) < gap) {
                overlaps = true;
                break;
            }
        }
        if (overlaps) continue;

        gm.rects.push_back(rect);
        for (int r = r0; r < r0 + h; ++r) {
            for (int c = c0; c < c0 + w; ++c) {
                gm.grid[static_cast<size_t>(r) * gm.cols + c] = 1;
            }
        }
    }

    gm.apply_inflation(inflate_radius);
    if (tries_out) *tries_out = tries;
    return gm;
}

bool segment_blocked(const GridMap& gm, double px, double py, double qx, double qy) {
    const int n = static_cast<int>(std::hypot(qx - px, qy - py) / (gm.resolution * 0.5)) + 1;
    for (int k = 0; k <= n; ++k) {
        const double t = static_cast<double>(k) / n;
        const double x = px + t * (qx - px);
        const double y = py + t * (qy - py);
        auto [r, c] = gm.world_to_grid(x, y);
        if (gm.in_bounds(r, c) && gm.plan_grid[static_cast<size_t>(r) * gm.cols + c] == 1) {
            return true;
        }
    }
    return false;
}

GridMap generate_valid_map(double width, double height, double resolution, int seed,
                           double start_x, double start_y, double end_x, double end_y,
                           double target_density, double min_detour, bool require_blocked,
                           int max_attempts, double min_side, double max_side,
                           double min_gap, double clear_radius, double inflate_radius,
                           int max_tries, MapInfo* info_out) {
    const double straight = std::hypot(end_x - start_x, end_y - start_y);

    for (int attempt = 0; attempt < max_attempts; ++attempt) {
        int tries = 0;
        GridMap gm = generate_forest_map(width, height, resolution, seed * 1000 + attempt,
                                         start_x, start_y, end_x, end_y, target_density,
                                         min_side, max_side, min_gap, clear_radius,
                                         inflate_radius, max_tries, &tries);
        auto s = gm.world_to_grid(start_x, start_y);
        auto e = gm.world_to_grid(end_x, end_y);
        if (!(gm.is_free(s.first, s.second) && gm.is_free(e.first, e.second))) continue;
        if (require_blocked && !segment_blocked(gm, start_x, start_y, end_x, end_y)) continue;

        AstarResult ar = astar(gm, s, e);
        if (!ar.found) continue;

        const double detour = ar.length * resolution / straight;
        if (detour < min_detour) continue;

        MapInfo info;
        info.seed = seed;
        info.attempt = attempt;
        info.tries = tries;
        info.target_density = target_density;
        info.actual_density = gm.mean();
        info.num_rects = static_cast<int>(gm.rects.size());
        info.path_length = ar.length * resolution;
        info.detour = detour;
        info.path = ar.path;
        if (info_out) *info_out = info;
        return gm;
    }
    throw std::runtime_error("generate_valid_map failed for seed=" + std::to_string(seed));
}

}  // namespace explore
