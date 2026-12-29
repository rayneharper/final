// Copied from HW2 (hw2_core/include/hw2_core/mpc.hpp); namespace hw2->explore, include path hw2_core->explore_core; E3 changes noted below.
// Linear MPC for a 2D double integrator, solved as a condensed box-constrained QP
// via cyclic coordinate descent (Eigen only, no external solver).
#pragma once

#include <Eigen/Dense>
#include <vector>

namespace explore {

struct MpcParams {
    double dt = 0.05;      // control period (s)
    int horizon = 20;      // prediction steps
    double q_pos = 10.0;   // position tracking weight
    double q_vel = 1.0;    // velocity tracking weight
    double r_acc = 0.1;    // control weight
    double u_max = 8.0;    // box constraint |u| <= u_max on each axis (m/s^2)
    int max_sweeps = 300;
    double tol = 1e-9;
};

class MpcController {
public:
    void setup(const MpcParams& p);

    // x0 = [px, py, vx, vy]; ref has horizon+1 states [px, py, vx, vy].
    // Returns u[0] = [ax, ay] (only the first control is applied).
    Eigen::Vector2d solve(const Eigen::Vector4d& x0,
                          const std::vector<Eigen::Vector4d>& ref);

    double last_solve_ms() const { return last_ms_; }
    int last_iters() const { return last_iters_; }
    const MpcParams& params() const { return p_; }

private:
    MpcParams p_;
    Eigen::Matrix4d A_;
    Eigen::Matrix<double, 4, 2> B_;
    Eigen::Matrix4d Q_;
    Eigen::Matrix2d R_;
    Eigen::Matrix4d P_inf_;  // DARE solution used as terminal weight
    Eigen::VectorXd U_warm_;
    double last_ms_ = 0.0;
    int last_iters_ = 0;
};

}  // namespace explore
