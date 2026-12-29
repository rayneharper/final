// Copied from HW2 (hw2_core/include/hw2_core/traj_check.hpp); namespace hw2->explore, include path hw2_core->explore_core; E3 changes noted below.
// Dense trajectory check on the raw obstacle grid: collision, velocity, acceleration.
#pragma once

#include "explore_core/grid_map.hpp"
#include "explore_core/minco_s3.hpp"
#include "explore_core/sdf.hpp"

namespace explore {

struct TrajCheck {
    int num_samples = 0;
    int collision_samples = 0;
    int collision_events = 0;
    double min_clearance = 1e9;  // SDF signed distance minimum (m)
    double v_max = 0.0;
    double a_max = 0.0;
};

TrajCheck check_trajectory(const GridMap& gm, const MincoS3& traj, double dt,
                           const Sdf* sdf = nullptr);

}  // namespace explore
