// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/include/hw2_core/astar.hpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.
// Ported from hw1/hw1.py (diagonal_ok + astar), lines 61-100.
#pragma once

#include <utility>
#include <vector>

#include "explore_core/grid_map.hpp"

namespace explore {

struct AstarResult {
    bool found = false;
    double length = 0.0;  // in cell units (diagonal = sqrt(2))
    std::vector<std::pair<int, int>> path;  // (row, col) from start to end
};

bool diagonal_ok(const GridMap& gm, int r, int c, int dr, int dc);

AstarResult astar(const GridMap& gm, std::pair<int, int> start_rc,
                  std::pair<int, int> end_rc);

}  // namespace explore
