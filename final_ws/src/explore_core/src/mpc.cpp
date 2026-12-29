// Copied from HW2 (hw2_core/src/mpc.cpp); namespace hw2->explore, include path hw2_core->explore_core; E3 changes noted below.
#include "explore_core/mpc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace explore {

void MpcController::setup(const MpcParams& p) {
    p_ = p;
    const double dt = p_.dt;

    A_.setIdentity();
    A_.block<2, 2>(0, 2) = dt * Eigen::Matrix2d::Identity();
    B_.setZero();
    B_.block<2, 2>(0, 0) = 0.5 * dt * dt * Eigen::Matrix2d::Identity();
    B_.block<2, 2>(2, 0) = dt * Eigen::Matrix2d::Identity();

    Q_.setZero();
    Q_.diagonal() << p_.q_pos, p_.q_pos, p_.q_vel, p_.q_vel;
    R_ = p_.r_acc * Eigen::Matrix2d::Identity();

    // Solve the discrete algebraic Riccati equation for a terminal weight.
    Eigen::Matrix4d P = Q_;
    for (int it = 0; it < 2000; ++it) {
        const Eigen::Matrix2d Rm = R_ + B_.transpose() * P * B_;
        const Eigen::Matrix4d Pn = Q_ + A_.transpose() * P * A_ -
                                   A_.transpose() * P * B_ * Rm.inverse() * B_.transpose() * P * A_;
        if ((Pn - P).norm() < 1e-10) {
            P = Pn;
            break;
        }
        P = Pn;
    }
    P_inf_ = P;

    U_warm_ = Eigen::VectorXd::Zero(2 * p_.horizon);
    last_ms_ = 0.0;
    last_iters_ = 0;
}

Eigen::Vector2d MpcController::solve(const Eigen::Vector4d& x0,
                                     const std::vector<Eigen::Vector4d>& ref) {
    const auto t0 = std::chrono::steady_clock::now();
    const int N = p_.horizon;
    const int nu = 2 * N;

    // Free response x_i = A^i x0 and sensitivities S[i][k] = A^{i-1-k} B.
    std::vector<Eigen::Vector4d> xf(N + 1);
    xf[0] = x0;
    std::vector<std::vector<Eigen::Matrix<double, 4, 2>>> S(N + 1);
    for (int i = 1; i <= N; ++i) {
        xf[i] = A_ * xf[i - 1];
        S[i].resize(i);
        for (int k = 0; k < i - 1; ++k) S[i][k] = A_ * S[i - 1][k];
        S[i][i - 1] = B_;
    }

    // Condensed QP: min 0.5 U^T H U + g^T U, box |U| <= u_max.
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(nu, nu);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(nu);
    for (int i = 1; i <= N; ++i) {
        const Eigen::Matrix4d W = (i == N) ? P_inf_ : Q_;
        const Eigen::Vector4d res = xf[i] - ref[i];
        for (int k = 0; k < i; ++k) {
            g.segment<2>(2 * k) += S[i][k].transpose() * W * res;
            for (int j = 0; j < i; ++j) {
                H.block<2, 2>(2 * k, 2 * j) += S[i][k].transpose() * W * S[i][j];
            }
        }
    }
    for (int k = 0; k < N; ++k) H.block<2, 2>(2 * k, 2 * k) += R_;

    // Warm start: shift the previous solution by one control step.
    Eigen::VectorXd U = Eigen::VectorXd::Zero(nu);
    if (U_warm_.size() == nu) {
        U.head(nu - 2) = U_warm_.tail(nu - 2);
        U.tail(2) = U_warm_.tail(2);
    }

    Eigen::VectorXd r = H * U + g;
    int iters = 0;
    for (int sweep = 0; sweep < p_.max_sweeps; ++sweep) {
        double max_delta = 0.0;
        for (int idx = 0; idx < nu; ++idx) {
            const double delta = -r(idx) / H(idx, idx);
            const double unew = std::min(std::max(U(idx) + delta, -p_.u_max), p_.u_max);
            const double d = unew - U(idx);
            if (d != 0.0) {
                U(idx) = unew;
                r += H.col(idx) * d;
                max_delta = std::max(max_delta, std::abs(d));
            }
        }
        ++iters;
        if (max_delta < p_.tol) break;
    }

    U_warm_ = U;
    last_iters_ = iters;
    const auto t1 = std::chrono::steady_clock::now();
    last_ms_ = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return U.head<2>();
}

}  // namespace explore
