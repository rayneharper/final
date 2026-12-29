// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/include/hw2_core/grid_map.hpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.
// Ported from hw1/hw1.py (GridMap + inflate), lines 15-54.
// Kept numerically identical: circular dilation, same indexing [row, col].
#pragma once

#include <cstdint>
#include <utility>
#include <vector>

namespace explore {

struct Rect {
    int c0, r0, c1, r1;
};

class GridMap {
public:
    double width = 0.0;
    double height = 0.0;
    double resolution = 0.0;
    int cols = 0;
    int rows = 0;

    // Raw obstacles ("hard" collision) and inflated obstacles (A* / replanning).
    std::vector<int8_t> grid;       // size rows*cols
    std::vector<int8_t> plan_grid;  // size rows*cols
    int inflate_cells = 0;
    std::vector<Rect> rects;

    GridMap() = default;
    GridMap(double width, double height, double resolution);

    void apply_inflation(double radius_m);

    std::pair<int, int> world_to_grid(double x, double y) const;   // (row, col)
    std::pair<double, double> grid_to_world(int row, int col) const;

    bool in_bounds(int row, int col) const;
    bool is_free(int row, int col) const;

    double mean() const;

    // Circular dilation of the raw grid by r_cells (hw1 inflate()).
    std::vector<int8_t> inflated_copy(int r_cells) const;

    int8_t& at(int row, int col) { return grid[row * cols + col]; }
    int8_t at(int row, int col) const { return grid[row * cols + col]; }
};

}  // namespace explore
