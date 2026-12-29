// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/include/hw2_core/path_utils.hpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.
// Ported from hw1/hw1.py (douglas_peucker), lines 199-223.
#pragma once

#include <array>
#include <vector>

namespace explore {

using Point2 = std::array<double, 2>;

// Returns retained point indices (ascending), including first and last.
std::vector<int> douglas_peucker(const std::vector<Point2>& points, double eps);

}  // namespace explore
