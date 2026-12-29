// Copied from HW2 (hw2_core/include/hw2_core/minco_s3.hpp); namespace hw2->explore, include path hw2_core->explore_core.
// E3 change: added a build() overload taking explicit headPVA / tailPVA
// (3x3 matrices, columns = position, velocity, acceleration; z = 0) so the
// local trajectory can start at the robot's actual (p, v, a).
// Thin 2D wrapper around GCOPTER's MINCO_S3NU (min-jerk, degree-5 pieces).
// GCOPTER uses 3D points; we embed 2D (x,y) with z=0.
#pragma once

#include <Eigen/Dense>
#include <utility>
#include <vector>

#include "gcopter/minco.hpp"

namespace explore {

class MincoS3 {
public:
    // waypoints: size m+1; times: size m. Endpoint velocity/acceleration are zero.
    void build(const std::vector<std::pair<double, double>>& waypoints,
               const std::vector<double>& times);
    // Explicit boundary states: columns of headPVA / tailPVA are P, V, A (z = 0).
    void build(const std::vector<std::pair<double, double>>& waypoints,
               const std::vector<double>& times, const Eigen::Matrix3d& headPVA,
               const Eigen::Matrix3d& tailPVA);

    Eigen::Vector2d eval(double t, int deriv = 0) const;
    Eigen::Vector3d eval3(double t, int deriv = 0) const;

    double total_time() const { return traj_.getTotalDuration(); }
    int piece_num() const { return m_; }

    minco::MINCO_S3NU& minco() { return minco_; }
    const minco::MINCO_S3NU& minco() const { return minco_; }
    const Trajectory<5>& trajectory() const { return traj_; }

private:
    minco::MINCO_S3NU minco_;
    Trajectory<5> traj_;
    int m_ = 0;
};

}  // namespace explore
