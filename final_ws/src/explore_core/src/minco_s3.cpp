// Copied from HW2 (hw2_core/src/minco_s3.cpp); namespace hw2->explore, include path hw2_core->explore_core.
// E3 change: added build() overload with explicit headPVA / tailPVA.
#include "explore_core/minco_s3.hpp"

#include <stdexcept>

namespace explore {

void MincoS3::build(const std::vector<std::pair<double, double>>& waypoints,
                    const std::vector<double>& times) {
    Eigen::Matrix3d headPVA = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d tailPVA = Eigen::Matrix3d::Zero();
    if (!waypoints.empty()) {
        headPVA.col(0) = Eigen::Vector3d(waypoints.front().first, waypoints.front().second, 0.0);
        tailPVA.col(0) = Eigen::Vector3d(waypoints.back().first, waypoints.back().second, 0.0);
    }
    build(waypoints, times, headPVA, tailPVA);
}

void MincoS3::build(const std::vector<std::pair<double, double>>& waypoints,
                    const std::vector<double>& times, const Eigen::Matrix3d& headPVA,
                    const Eigen::Matrix3d& tailPVA) {
    m_ = static_cast<int>(times.size());
    if (m_ < 1 || static_cast<int>(waypoints.size()) != m_ + 1) {
        throw std::invalid_argument("MincoS3::build: need waypoints.size() == times.size()+1, times non-empty");
    }

    // Interior waypoints (m-1 of them), 3 x (m-1), z = 0.
    Eigen::Matrix3Xd inPs(3, m_ - 1);
    for (int i = 1; i < m_; ++i) {
        inPs.col(i - 1) = Eigen::Vector3d(waypoints[i].first, waypoints[i].second, 0.0);
    }

    Eigen::VectorXd T(m_);
    for (int i = 0; i < m_; ++i) T(i) = times[i];

    minco_.setConditions(headPVA, tailPVA, m_);
    minco_.setParameters(inPs, T);
    minco_.getTrajectory(traj_);
}

Eigen::Vector3d MincoS3::eval3(double t, int deriv) const {
    switch (deriv) {
        case 0: return traj_.getPos(t);
        case 1: return traj_.getVel(t);
        case 2: return traj_.getAcc(t);
        case 3: return traj_.getJer(t);
        default: throw std::invalid_argument("MincoS3::eval3: deriv must be 0..3");
    }
}

Eigen::Vector2d MincoS3::eval(double t, int deriv) const {
    return eval3(t, deriv).head<2>();
}

}  // namespace explore
