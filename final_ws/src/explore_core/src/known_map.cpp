#include "explore_core/known_map.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace explore {

KnownMap::KnownMap(double width, double height, double resolution, double inflate_radius)
    : width_(width),
      height_(height),
      resolution_(resolution),
      plan_map_(width, height, resolution) {
    rows_ = plan_map_.rows;
    cols_ = plan_map_.cols;
    inflate_cells_ = static_cast<int>(std::nearbyint(inflate_radius / resolution));
    state_.assign(static_cast<size_t>(rows_) * cols_, UNKNOWN);
}

CellState KnownMap::state(int row, int col) const {
    if (!in_bounds(row, col)) return UNKNOWN;
    return static_cast<CellState>(state_[idx(row, col)]);
}

bool KnownMap::mark_free(int row, int col) {
    if (!in_bounds(row, col)) return false;
    uint8_t& s = state_[idx(row, col)];
    if (s == FREE) return false;
    if (s == OCCUPIED) {
        // Noiseless static truth: a previously observed obstacle cannot turn free.
        ++conflicts_;
        assert(false && "KnownMap: observation tried to change OCCUPIED to FREE");
        return false;
    }
    s = FREE;
    return true;
}

bool KnownMap::mark_occupied(int row, int col) {
    if (!in_bounds(row, col)) return false;
    uint8_t& s = state_[idx(row, col)];
    if (s == OCCUPIED) return false;
    if (s == FREE) {
        ++conflicts_;
        assert(false && "KnownMap: observation tried to change FREE to OCCUPIED");
        return false;
    }
    s = OCCUPIED;
    return true;
}

void KnownMap::refresh_planning() {
    for (size_t i = 0; i < state_.size(); ++i) {
        plan_map_.grid[i] = (state_[i] == OCCUPIED) ? 1 : 0;
    }
    // Inflate ONLY known occupied cells (unknown cells are not obstacles here).
    plan_map_.plan_grid = plan_map_.inflated_copy(inflate_cells_);
    for (size_t i = 0; i < state_.size(); ++i) {
        // UNKNOWN is non-traversable; passable = FREE and not inflated-occupied.
        if (state_[i] != FREE) plan_map_.plan_grid[i] = 1;
    }
}

bool KnownMap::passable(int row, int col) const {
    return plan_map_.is_free(row, col);
}

double KnownMap::clearance(double x, double y, double max_dist) const {
    const double res = resolution_;
    const int c0 = std::max(0, static_cast<int>(std::floor((x - max_dist) / res)));
    const int c1 = std::min(cols_ - 1, static_cast<int>(std::floor((x + max_dist) / res)));
    const int r0 = std::max(0, static_cast<int>(std::floor((y - max_dist) / res)));
    const int r1 = std::min(rows_ - 1, static_cast<int>(std::floor((y + max_dist) / res)));
    double best = max_dist;
    for (int r = r0; r <= r1; ++r) {
        for (int c = c0; c <= c1; ++c) {
            if (passable(r, c)) continue;
            const double x0 = c * res, x1 = (c + 1) * res;
            const double y0 = r * res, y1 = (r + 1) * res;
            const double dx = (x < x0) ? (x0 - x) : ((x > x1) ? (x - x1) : 0.0);
            const double dy = (y < y0) ? (y0 - y) : ((y > y1) ? (y - y1) : 0.0);
            const double d = std::hypot(dx, dy);
            if (d < best) best = d;
        }
    }
    // Map border (outside the map is non-passable).
    best = std::min(best, std::max(0.0, std::min({x, width_ - x, y, height_ - y})));
    return best;
}

long KnownMap::count(CellState s) const {
    long n = 0;
    for (uint8_t v : state_) {
        if (v == static_cast<uint8_t>(s)) ++n;
    }
    return n;
}

std::pair<int, int> KnownMap::world_to_grid(double x, double y) const {
    return {static_cast<int>(std::floor(y / resolution_)),
            static_cast<int>(std::floor(x / resolution_))};
}

std::pair<double, double> KnownMap::grid_to_world(int row, int col) const {
    return {(col + 0.5) * resolution_, (row + 0.5) * resolution_};
}

}  // namespace explore
