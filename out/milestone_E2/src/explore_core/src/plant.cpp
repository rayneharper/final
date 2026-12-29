// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/src/plant.cpp;
// namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.
#include "explore_core/plant.hpp"

#include <algorithm>
#include <cmath>

namespace explore {

void Plant::init(double px, double py) {
    p_ = Eigen::Vector2d(px, py);
    v_ = Eigen::Vector2d::Zero();
    a_act_ = Eigen::Vector2d::Zero();
}

void Plant::step(const Eigen::Vector2d& u, double dt) {
    const int n = std::max(1, static_cast<int>(std::ceil(dt / params_.dt_sub)));
    const double h = dt / n;
    for (int k = 0; k < n; ++k) {
        // Semi-implicit Euler.
        a_act_ += h * (u - a_act_) / params_.tau_lag;
        v_ += h * (-params_.k_drag * v_ + a_act_);
        p_ += h * v_;
    }
}

}  // namespace explore
