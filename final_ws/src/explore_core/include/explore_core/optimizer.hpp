// Copied from HW2 (hw2_core/include/hw2_core/optimizer.hpp); namespace hw2->explore, include path hw2_core->explore_core.
// E3 change: optimize_minco() accepts start/end velocity & acceleration
// (default zero = HW2 behaviour) and returns headPVA / tailPVA in OptResult.
// One-shot (Mode A) MINCO trajectory optimization over interior points q and tau.
#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>

#include "explore_core/grid_map.hpp"
#include "explore_core/minco_cost.hpp"

namespace explore {

struct OptOptions {
    int piece_num = 12;
    double v_ref = 1.0;   // m/s, initial time allocation
    double T_min = 0.4;   // s
    int mem_size = 32;
    int past = 3;
    int max_iterations = 500;
    int max_linesearch = 64;  // L-BFGS default (diag: E-d replay uses 256)
    double delta = 1e-6;
    double g_epsilon = 1e-6;
    double min_step = 1e-32;
};

struct OptResult {
    std::vector<std::array<double, 2>> waypoints;  // m+1
    std::vector<double> times;                     // m
    Eigen::Matrix3d head_pva = Eigen::Matrix3d::Zero();  // columns P, V, A
    Eigen::Matrix3d tail_pva = Eigen::Matrix3d::Zero();  // columns P, V, A
    double cost = 0.0;
    double time_ms = 0.0;
    int iterations = 0;
    int evals = 0;  // number of cost/gradient evaluations (diag)
    int ret = -999;
    bool success = false;
};

// Arc-length resampling of a polyline into `seg_num` segments (seg_num+1 points).
std::vector<std::array<double, 2>> resample_path(
    const std::vector<std::array<double, 2>>& path, int seg_num);

OptResult optimize_minco(const GridMap& gm, double sx, double sy, double ex, double ey,
                         const std::vector<std::array<double, 2>>& init_path,
                         const CostWeights& w, const OptOptions& opt,
                         const Eigen::Vector2d& start_vel = Eigen::Vector2d::Zero(),
                         const Eigen::Vector2d& start_acc = Eigen::Vector2d::Zero(),
                         const Eigen::Vector2d& end_vel = Eigen::Vector2d::Zero(),
                         const Eigen::Vector2d& end_acc = Eigen::Vector2d::Zero());

}  // namespace explore
