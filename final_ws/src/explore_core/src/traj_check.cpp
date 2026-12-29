// Copied from HW2 (hw2_core/src/traj_check.cpp); namespace hw2->explore, include path hw2_core->explore_core; E3 changes noted below.
#include "explore_core/traj_check.hpp"

#include <algorithm>
#include <cmath>

namespace explore {

TrajCheck check_trajectory(const GridMap& gm, const MincoS3& traj, double dt, const Sdf* sdf) {
    TrajCheck out;
    const double total = traj.total_time();
    // E3 robustness (2026-12-29): degenerate (non-finite / absurdly long)
    // trajectories fail the post-check instead of overrunning the sampler.
    if (!std::isfinite(total) || total <= 0.0 || total > 1e4) {
        out.collision_samples = 1;
        out.collision_events = 1;
        out.v_max = 1e9;
        out.a_max = 1e9;
        return out;
    }
    const int n = std::max(1, static_cast<int>(std::ceil(total / dt)));

    bool prev_hit = false;
    for (int k = 0; k <= n; ++k) {
        const double t = std::min(static_cast<double>(k) * dt, total);
        const Eigen::Vector2d p = traj.eval(t, 0);
        const Eigen::Vector2d v = traj.eval(t, 1);
        const Eigen::Vector2d a = traj.eval(t, 2);
        ++out.num_samples;

        bool hit = !p.allFinite();
        if (!hit) {
            const int col = static_cast<int>(std::floor(p.x() / gm.resolution));
            const int row = static_cast<int>(std::floor(p.y() / gm.resolution));
            hit = (row < 0 || row >= gm.rows || col < 0 || col >= gm.cols);
            if (!hit) hit = gm.grid[static_cast<size_t>(row) * gm.cols + col] == 1;
        }
        if (hit) {
            ++out.collision_samples;
            if (!prev_hit) ++out.collision_events;
        }
        prev_hit = hit;

        if (sdf && p.allFinite()) {
            out.min_clearance = std::min(out.min_clearance, sdf->value(p.x(), p.y()));
        }
        if (!v.allFinite()) {
            out.v_max = 1e9;
        } else {
            out.v_max = std::max(out.v_max, v.norm());
        }
        if (!a.allFinite()) {
            out.a_max = 1e9;
        } else {
            out.a_max = std::max(out.a_max, a.norm());
        }
    }
    return out;
}

}  // namespace explore
