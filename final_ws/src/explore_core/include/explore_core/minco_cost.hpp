// Copied from HW2 (hw2_core/include/hw2_core/minco_cost.hpp); namespace hw2->explore, include path hw2_core->explore_core.
// E3 change: setup() accepts non-zero start velocity/acceleration (and optional
// non-zero end velocity/acceleration); defaults keep the HW2 behaviour (zero).
// MINCO trajectory cost with analytic gradients w.r.t. interior points q and tau.
// T_i = exp(tau_i). Penalties sampled per piece; adjoint via MINCO propogateGrad.
#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>

#include "explore_core/grid_map.hpp"
#include "explore_core/sdf.hpp"

namespace explore {

struct CostWeights {
    double energy = 1.0;
    double time = 0.0;
    double obstacle = 0.0;
    double velocity = 0.0;
    double acceleration = 0.0;
    double d_safe = 0.4;   // m
    double v_max = 2.0;    // m/s
    double a_max = 4.0;    // m/s^2
    int samples_per_piece = 8;
    // E3 (confirmed 2026-12-29, R2 fix): continuous map-border obstacle on by
    // default (see Sdf); settable off only for diagnostic comparisons.
    bool boundary_obstacle = true;
};

// E3 diagnostics (filled only when evaluate() is called with a non-null diag):
// cost component breakdown and penalty statistics at the evaluated (q, tau).
struct MincoCostDiag {
    double cost_energy = 0.0;
    double cost_time = 0.0;
    double cost_obstacle = 0.0;
    double cost_velocity = 0.0;
    double cost_acceleration = 0.0;
    int total_samples = 0;
    int obst_pen_samples = 0;
    int vel_pen_samples = 0;
    int acc_pen_samples = 0;
    double max_obst_pen = 0.0;  // max (d_safe - d) over samples [m]
    double min_sdf = 1e9;       // min SDF value over samples [m]
};

class MincoCost {
public:
    void setup(const GridMap& gm, double sx, double sy, double ex, double ey,
               const CostWeights& w,
               const Eigen::Vector2d& start_vel = Eigen::Vector2d::Zero(),
               const Eigen::Vector2d& start_acc = Eigen::Vector2d::Zero(),
               const Eigen::Vector2d& end_vel = Eigen::Vector2d::Zero(),
               const Eigen::Vector2d& end_acc = Eigen::Vector2d::Zero());

    // q: m-1 interior points; tau: m. Cost = w_e*E_jerk + w_t*sum(T) + penalties.
    double evaluate(const std::vector<std::array<double, 2>>& q,
                    const std::vector<double>& tau,
                    std::vector<std::array<double, 2>>* gq = nullptr,
                    std::vector<double>* gtau = nullptr,
                    MincoCostDiag* diag = nullptr) const;

    const Sdf& sdf() const { return sdf_; }

private:
    Sdf sdf_;
    CostWeights w_;
    double sx_ = 0, sy_ = 0, ex_ = 0, ey_ = 0;
    Eigen::Vector2d sv_ = Eigen::Vector2d::Zero(), sa_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d ev_ = Eigen::Vector2d::Zero(), ea_ = Eigen::Vector2d::Zero();
};

}  // namespace explore
