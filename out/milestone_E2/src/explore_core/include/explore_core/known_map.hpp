// Tri-state exploration map: UNKNOWN / FREE / OCCUPIED.
// Planning view: only OCCUPIED cells are inflated (0.4 m by default);
// UNKNOWN cells are treated as non-traversable and are NOT inflated.
//
// Coordinates (same as hw1/hw2): world x in [0, width], y in [0, height], meters.
// Grid index (row, col): row = floor(y / res), col = floor(x / res).
// Cell (r, c) covers [c*res, (c+1)*res) x [r*res, (r+1)*res); centre at
// ((c+0.5)*res, (r+0.5)*res).
#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "explore_core/grid_map.hpp"

namespace explore {

enum CellState : uint8_t {
    UNKNOWN = 0,
    FREE = 1,
    OCCUPIED = 2,
};

class KnownMap {
public:
    KnownMap(double width, double height, double resolution, double inflate_radius = 0.4);

    double width() const { return width_; }
    double height() const { return height_; }
    double resolution() const { return resolution_; }
    int rows() const { return rows_; }
    int cols() const { return cols_; }
    int inflate_cells() const { return inflate_cells_; }

    bool in_bounds(int row, int col) const { return row >= 0 && row < rows_ && col >= 0 && col < cols_; }

    // Raw tri-state access; out of bounds returns UNKNOWN.
    CellState state(int row, int col) const;

    // Sensor observation updates. Only UNKNOWN may become FREE/OCCUPIED.
    // OCCUPIED -> FREE (or FREE -> OCCUPIED) is impossible with a noiseless
    // static world: it increments conflicts() and trips an assert.
    bool mark_free(int row, int col);
    bool mark_occupied(int row, int col);

    // Number of contradictory observations so far (must stay 0).
    int conflicts() const { return conflicts_; }

    // Rebuild the planning map from current states:
    //   blocked = (state != FREE) OR within inflation radius of a known OCCUPIED cell.
    void refresh_planning();
    bool passable(int row, int col) const;
    const GridMap& plan_grid_map() const { return plan_map_; }

    // Distance [m] from world point (x, y) to the nearest non-passable cell
    // rectangle of the planning map (or the map border), capped at max_dist.
    // Uses only the planning map (no truth).
    double clearance(double x, double y, double max_dist = 1.0) const;

    long count(CellState s) const;

    std::pair<int, int> world_to_grid(double x, double y) const;
    std::pair<double, double> grid_to_world(int row, int col) const;

private:
    double width_ = 0.0;
    double height_ = 0.0;
    double resolution_ = 0.0;
    int rows_ = 0;
    int cols_ = 0;
    int inflate_cells_ = 0;
    std::vector<uint8_t> state_;  // rows_ * cols_
    GridMap plan_map_;            // grid = known occupied; plan_grid = blocked (1)
    int conflicts_ = 0;

    std::size_t idx(int row, int col) const {
        return static_cast<std::size_t>(row) * static_cast<std::size_t>(cols_) +
               static_cast<std::size_t>(col);
    }
};

}  // namespace explore
