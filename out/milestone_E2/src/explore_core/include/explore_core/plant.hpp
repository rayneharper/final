// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/include/hw2_core/plant.hpp;
// namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.
// Deliberately different plant: velocity drag + first-order acceleration lag.
//   pdot = v,  vdot = -k_drag * v + a_act,  adot_act = (u - a_act) / tau_lag
#pragma once

#include <Eigen/Dense>

namespace explore {

struct PlantParams {
    double k_drag = 0.5;   // 1/s
    double tau_lag = 0.1;  // s
    double dt_sub = 0.001; // integration substep (s)
};

class Plant {
public:
    void init(double px, double py);
    void set_params(const PlantParams& p) { params_ = p; }

    void step(const Eigen::Vector2d& u, double dt);

    Eigen::Vector4d state() const { return Eigen::Vector4d(p_.x(), p_.y(), v_.x(), v_.y()); }
    Eigen::Vector2d position() const { return p_; }
    Eigen::Vector2d velocity() const { return v_; }
    Eigen::Vector2d accel_actual() const { return a_act_; }

private:
    PlantParams params_;
    Eigen::Vector2d p_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d v_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d a_act_ = Eigen::Vector2d::Zero();
};

}  // namespace explore
