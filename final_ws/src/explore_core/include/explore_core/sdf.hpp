// Copied from HW2 (hw2_core/include/hw2_core/sdf.hpp); namespace hw2->explore, include path hw2_core->explore_core; E3 changes noted below.
// Signed distance field from the raw obstacle grid:
//   sdf = EDT(free) - EDT(obstacle)  (in meters)
// Bilinear interpolation of value and gradient.
#pragma once

#include <vector>

#include "explore_core/grid_map.hpp"

namespace explore {

class Sdf {
public:
    void build(const GridMap& gm);

    // Signed distance (m) and its gradient (unitless) at world point (x, y).
    void query(double x, double y, double& d, double& gx, double& gy) const;
    double value(double x, double y) const;

    bool empty() const { return sdf_.empty(); }

    // E3 (confirmed 2026-12-29, R2 fix): map border is treated as a continuous
    // obstacle by default. The in-map bilinear value is clamped by the distance
    // to the map border (min with x, W-x, y, H-y), so it meets the out-of-map
    // branch (-distance outside the border) continuously. Without this clamp
    // the field jumps by several metres at the border (see e3_check T2).
    // The setter is kept for diagnostic comparisons only.
    bool boundary_obstacle() const { return boundary_obstacle_; }
    void set_boundary_obstacle(bool v) { boundary_obstacle_ = v; }

private:
    int rows_ = 0;
    int cols_ = 0;
    double res_ = 0.0;
    bool boundary_obstacle_ = true;
    std::vector<double> sdf_;
};

}  // namespace explore
