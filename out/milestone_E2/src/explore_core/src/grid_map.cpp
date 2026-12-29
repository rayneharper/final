#include "explore_core/grid_map.hpp"
// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/src/grid_map.cpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.

#include <cmath>

namespace explore {

GridMap::GridMap(double width_, double height_, double resolution_)
    : width(width_), height(height_), resolution(resolution_) {
    // hw1: int(round(width / resolution)) ; Python round is half-to-even,
    // which matches std::nearbyint under the default rounding mode.
    cols = static_cast<int>(std::nearbyint(width / resolution));
    rows = static_cast<int>(std::nearbyint(height / resolution));
    grid.assign(static_cast<size_t>(rows) * cols, 0);
    plan_grid = grid;
}

std::pair<int, int> GridMap::world_to_grid(double x, double y) const {
    // hw1: (int(y / res), int(x / res)); C++ cast truncates toward zero, same as int().
    return {static_cast<int>(y / resolution), static_cast<int>(x / resolution)};
}

std::pair<double, double> GridMap::grid_to_world(int row, int col) const {
    return {(col + 0.5) * resolution, (row + 0.5) * resolution};
}

bool GridMap::in_bounds(int row, int col) const {
    return 0 <= row && row < rows && 0 <= col && col < cols;
}

bool GridMap::is_free(int row, int col) const {
    return in_bounds(row, col) && plan_grid[static_cast<size_t>(row) * cols + col] == 0;
}

double GridMap::mean() const {
    if (rows == 0 || cols == 0) return 0.0;
    long sum = 0;
    for (int8_t v : grid) sum += v;
    return static_cast<double>(sum) / (static_cast<long>(rows) * cols);
}

std::vector<int8_t> GridMap::inflated_copy(int r_cells) const {
    if (r_cells <= 0) return grid;
    std::vector<int8_t> out = grid;
    // Disk-shaped dilation: every obstacle cell lights up all cells within r_cells.
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (grid[static_cast<size_t>(r) * cols + c] == 0) continue;
            for (int dr = -r_cells; dr <= r_cells; ++dr) {
                for (int dc = -r_cells; dc <= r_cells; ++dc) {
                    if (dr * dr + dc * dc > r_cells * r_cells) continue;
                    int nr = r + dr, nc = c + dc;
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    out[static_cast<size_t>(nr) * cols + nc] = 1;
                }
            }
        }
    }
    return out;
}

void GridMap::apply_inflation(double radius_m) {
    inflate_cells = static_cast<int>(std::nearbyint(radius_m / resolution));
    plan_grid = inflated_copy(inflate_cells);
}

}  // namespace explore
