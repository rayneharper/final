// Copied from HW2 (hw2_core/src/minco_cost.cpp); namespace hw2->explore, include path hw2_core->explore_core.
// E3 change: setup() stores start/end velocity & acceleration and fills the
// velocity / acceleration columns of headPVA / tailPVA (HW2 left them zero).
#include "explore_core/minco_cost.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "gcopter/minco.hpp"

namespace explore {

void MincoCost::setup(const GridMap& gm, double sx, double sy, double ex, double ey,
                      const CostWeights& w, const Eigen::Vector2d& start_vel,
                      const Eigen::Vector2d& start_acc, const Eigen::Vector2d& end_vel,
                      const Eigen::Vector2d& end_acc) {
    sdf_.build(gm);
    sdf_.set_boundary_obstacle(w.boundary_obstacle);
    w_ = w;
    sx_ = sx;
    sy_ = sy;
    ex_ = ex;
    ey_ = ey;
    sv_ = start_vel;
    sa_ = start_acc;
    ev_ = end_vel;
    ea_ = end_acc;
}

double MincoCost::evaluate(const std::vector<std::array<double, 2>>& q,
                           const std::vector<double>& tau,
                           std::vector<std::array<double, 2>>* gq,
                           std::vector<double>* gtau,
                           MincoCostDiag* diag) const {
    const int m = static_cast<int>(tau.size());
    if (m < 1 || static_cast<int>(q.size()) != m - 1) {
        throw std::invalid_argument("MincoCost::evaluate: need q.size() == tau.size()-1");
    }
    if (diag) *diag = MincoCostDiag();

    // --- Build MINCO coefficients C(q,T) ---
    Eigen::Matrix3d headPVA = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d tailPVA = Eigen::Matrix3d::Zero();
    headPVA.col(0) = Eigen::Vector3d(sx_, sy_, 0.0);
    headPVA.col(1) = Eigen::Vector3d(sv_.x(), sv_.y(), 0.0);
    headPVA.col(2) = Eigen::Vector3d(sa_.x(), sa_.y(), 0.0);
    tailPVA.col(0) = Eigen::Vector3d(ex_, ey_, 0.0);
    tailPVA.col(1) = Eigen::Vector3d(ev_.x(), ev_.y(), 0.0);
    tailPVA.col(2) = Eigen::Vector3d(ea_.x(), ea_.y(), 0.0);

    Eigen::Matrix3Xd inPs(3, m - 1);
    for (int i = 0; i < m - 1; ++i) {
        inPs.col(i) = Eigen::Vector3d(q[i][0], q[i][1], 0.0);
    }
    Eigen::VectorXd T(m);
    for (int i = 0; i < m; ++i) T(i) = std::exp(tau[i]);

    minco::MINCO_S3NU minco;
    minco.setConditions(headPVA, tailPVA, m);
    minco.setParameters(inPs, T);
    const Eigen::MatrixX3d& b = minco.getCoeffs();  // (6m x 3), rows c0..c5 per piece

    // --- Energy + time terms ---
    double energy = 0.0;
    minco.getEnergy(energy);

    Eigen::MatrixX3d gdC(6 * m, 3);
    Eigen::VectorXd gdT(m);
    minco.getEnergyPartialGradByCoeffs(gdC);
    minco.getEnergyPartialGradByTimes(gdT);
    gdC *= w_.energy;
    gdT *= w_.energy;
    gdT.array() += w_.time;

    double cost = w_.energy * energy + w_.time * T.sum();
    if (diag) {
        diag->cost_energy = w_.energy * energy;
        diag->cost_time = w_.time * T.sum();
    }

    // --- Sampled penalties (obstacle / velocity / acceleration) ---
    const int K = std::max(1, w_.samples_per_piece);
    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < K; ++j) {
            const double alpha = (j + 0.5) / K;
            if (diag) ++diag->total_samples;
            const double ts = alpha * T(i);

            // p, v, a, jerk of piece i at local time ts.
            Eigen::Vector3d p = Eigen::Vector3d::Zero();
            Eigen::Vector3d v = Eigen::Vector3d::Zero();
            Eigen::Vector3d a = Eigen::Vector3d::Zero();
            Eigen::Vector3d jk = Eigen::Vector3d::Zero();
            double tp = 1.0;
            for (int k = 0; k <= 5; ++k) {
                const Eigen::Vector3d ck = b.row(6 * i + k).transpose();
                p += ck * tp;
                if (k >= 1) v += ck * (k * std::pow(ts, k - 1));
                if (k >= 2) a += ck * (k * (k - 1) * std::pow(ts, k - 2));
                if (k >= 3) jk += ck * (k * (k - 1) * (k - 2) * std::pow(ts, k - 3));
                tp *= ts;
            }

            Eigen::Vector3d gp = Eigen::Vector3d::Zero();
            Eigen::Vector3d gv = Eigen::Vector3d::Zero();
            Eigen::Vector3d ga = Eigen::Vector3d::Zero();
            const Eigen::Vector3d gj = Eigen::Vector3d::Zero();

            if (w_.obstacle > 0.0) {
                double d, gx, gy;
                sdf_.query(p.x(), p.y(), d, gx, gy);
                const double pen = w_.d_safe - d;
                if (diag) diag->min_sdf = std::min(diag->min_sdf, d);
                if (pen > 0.0) {
                    cost += w_.obstacle * pen * pen * pen;
                    const double dphi = -3.0 * pen * pen;
                    gp.x() = w_.obstacle * dphi * gx;
                    gp.y() = w_.obstacle * dphi * gy;
                    if (diag) {
                        diag->cost_obstacle += w_.obstacle * pen * pen * pen;
                        ++diag->obst_pen_samples;
                        diag->max_obst_pen = std::max(diag->max_obst_pen, pen);
                    }
                }
            }
            if (w_.velocity > 0.0) {
                const double sp = v.head<2>().norm();
                const double pen = sp - w_.v_max;
                if (pen > 0.0) {
                    cost += w_.velocity * pen * pen * pen;
                    if (diag) {
                        diag->cost_velocity += w_.velocity * pen * pen * pen;
                        ++diag->vel_pen_samples;
                    }
                    if (sp > 1e-12) {
                        const double dphi = 3.0 * pen * pen;
                        gv = w_.velocity * dphi * v / sp;
                    }
                }
            }
            if (w_.acceleration > 0.0) {
                const double an = a.head<2>().norm();
                const double pen = an - w_.a_max;
                if (pen > 0.0) {
                    cost += w_.acceleration * pen * pen * pen;
                    if (diag) {
                        diag->cost_acceleration += w_.acceleration * pen * pen * pen;
                        ++diag->acc_pen_samples;
                    }
                    if (an > 1e-12) {
                        const double dphi = 3.0 * pen * pen;
                        ga = w_.acceleration * dphi * a / an;
                    }
                }
            }

            // Chain to coefficients c_k and to T_i (ts = alpha*T_i at fixed alpha).
            for (int k = 0; k <= 5; ++k) {
                const double tk = std::pow(ts, k);
                const double dvk = (k >= 1) ? k * std::pow(ts, k - 1) : 0.0;
                const double dak = (k >= 2) ? k * (k - 1) * std::pow(ts, k - 2) : 0.0;
                const double djk = (k >= 3) ? k * (k - 1) * (k - 2) * std::pow(ts, k - 3) : 0.0;
                gdC.row(6 * i + k) += gp * tk + gv * dvk + ga * dak + gj * djk;
            }
            gdT(i) += alpha * (gp.dot(v) + gv.dot(a) + ga.dot(jk) + gj.dot(Eigen::Vector3d::Zero()));
        }
    }

    // --- Propagate coefficient/time gradients back to q and T, then tau ---
    Eigen::Matrix3Xd gradByPoints;
    Eigen::VectorXd gradByTimes;
    minco.propogateGrad(gdC, gdT, gradByPoints, gradByTimes);

    if (gq) {
        gq->resize(m - 1);
        for (int i = 0; i < m - 1; ++i) {
            (*gq)[i] = {gradByPoints(0, i), gradByPoints(1, i)};
        }
    }
    if (gtau) {
        gtau->resize(m);
        for (int i = 0; i < m; ++i) {
            (*gtau)[i] = gradByTimes(i) * T(i);  // dT/dtau = T
        }
    }
    return cost;
}

}  // namespace explore
