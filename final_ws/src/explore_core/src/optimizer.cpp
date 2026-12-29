// Copied from HW2 (hw2_core/src/optimizer.cpp); namespace hw2->explore, include path hw2_core->explore_core; E3 changes noted below.
#include "explore_core/optimizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "gcopter/lbfgs.hpp"

namespace explore {

std::vector<std::array<double, 2>> resample_path(
    const std::vector<std::array<double, 2>>& path, int seg_num) {
    if (path.size() < 2 || seg_num < 1) return path;

    // E3 (2026-12-29): drop consecutive duplicate points so the arc-length
    // table is strictly increasing (guards division by zero-length segments
    // when init_path repeats the robot position / path vertices).
    std::vector<std::array<double, 2>> pts;
    pts.reserve(path.size());
    for (const auto& p : path) {
        if (pts.empty() || std::hypot(p[0] - pts.back()[0], p[1] - pts.back()[1]) > 1e-12) {
            pts.push_back(p);
        }
    }
    if (pts.size() < 2) return path;

    const int n = static_cast<int>(pts.size());
    std::vector<double> s(n, 0.0);
    for (int i = 1; i < n; ++i) {
        s[i] = s[i - 1] + std::hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
    }
    const double L = s.back();
    if (L < 1e-12) return path;

    std::vector<std::array<double, 2>> out;
    out.reserve(seg_num + 1);
    int j = 0;
    for (int i = 0; i <= seg_num; ++i) {
        const double target = L * i / seg_num;
        while (j < n - 2 && s[j + 1] < target) ++j;
        const double seglen = s[j + 1] - s[j];
        const double u = (seglen > 1e-12) ? (target - s[j]) / seglen : 0.0;
        out.push_back({pts[j][0] + u * (pts[j + 1][0] - pts[j][0]),
                       pts[j][1] + u * (pts[j + 1][1] - pts[j][1])});
    }
    out.front() = pts.front();
    out.back() = pts.back();
    return out;
}

namespace {

struct EvalCtx {
    const MincoCost* cost = nullptr;
    int m = 0;
    int evals = 0;
    std::vector<double> history;
};

double eval_cb(void* instance, const Eigen::VectorXd& x, Eigen::VectorXd& g) {
    auto* ctx = static_cast<EvalCtx*>(instance);
    ++ctx->evals;
    const int m = ctx->m;
    const int nq = m - 1;

    std::vector<std::array<double, 2>> q(nq);
    std::vector<double> tau(m);
    for (int i = 0; i < nq; ++i) q[i] = {x[2 * i], x[2 * i + 1]};
    for (int i = 0; i < m; ++i) tau[i] = x[2 * nq + i];

    std::vector<std::array<double, 2>> gq;
    std::vector<double> gtau;
    const double c = ctx->cost->evaluate(q, tau, &gq, &gtau);

    g.resize(x.size());
    for (int i = 0; i < nq; ++i) {
        g[2 * i] = gq[i][0];
        g[2 * i + 1] = gq[i][1];
    }
    for (int i = 0; i < m; ++i) g[2 * nq + i] = gtau[i];
    return c;
}

int progress_cb(void* instance, const Eigen::VectorXd&, const Eigen::VectorXd&, const double fx,
                double, int, int) {
    auto* ctx = static_cast<EvalCtx*>(instance);
    ctx->history.push_back(fx);
    return 0;
}

}  // namespace

OptResult optimize_minco(const GridMap& gm, double sx, double sy, double ex, double ey,
                         const std::vector<std::array<double, 2>>& init_path,
                         const CostWeights& w, const OptOptions& opt,
                         const Eigen::Vector2d& start_vel, const Eigen::Vector2d& start_acc,
                         const Eigen::Vector2d& end_vel, const Eigen::Vector2d& end_acc) {
    const int m = opt.piece_num;
    if (m < 1) throw std::invalid_argument("optimize_minco: piece_num must be >= 1");

    std::vector<std::array<double, 2>> wp = resample_path(init_path, m);
    if (static_cast<int>(wp.size()) != m + 1) {
        throw std::runtime_error("optimize_minco: resample failed");
    }
    wp.front() = {sx, sy};
    wp.back() = {ex, ey};

    const int nq = m - 1;
    Eigen::VectorXd x(2 * nq + m);
    for (int i = 0; i < nq; ++i) {
        x[2 * i] = wp[i + 1][0];
        x[2 * i + 1] = wp[i + 1][1];
    }
    std::vector<double> T(m);
    for (int i = 0; i < m; ++i) {
        const double d = std::hypot(wp[i + 1][0] - wp[i][0], wp[i + 1][1] - wp[i][1]);
        T[i] = std::max(d / opt.v_ref, opt.T_min);
        x[2 * nq + i] = std::log(T[i]);
    }

    MincoCost cost;
    cost.setup(gm, sx, sy, ex, ey, w, start_vel, start_acc, end_vel, end_acc);

    EvalCtx ctx;
    ctx.cost = &cost;
    ctx.m = m;

    lbfgs::lbfgs_parameter_t param;
    param.mem_size = opt.mem_size;
    param.past = opt.past;
    param.max_iterations = opt.max_iterations;
    param.max_linesearch = opt.max_linesearch;
    param.delta = opt.delta;
    param.g_epsilon = opt.g_epsilon;
    param.min_step = opt.min_step;

    double f = 0.0;
    const auto t0 = std::chrono::steady_clock::now();
    const int ret = lbfgs::lbfgs_optimize(x, f, eval_cb, nullptr, progress_cb, &ctx, param);
    const auto t1 = std::chrono::steady_clock::now();

    OptResult res;
    res.cost = f;
    res.ret = ret;
    res.success = ret >= 0;
    res.iterations = static_cast<int>(ctx.history.size());
    res.evals = ctx.evals;
    res.time_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.waypoints.resize(m + 1);
    for (int i = 0; i < nq; ++i) res.waypoints[i + 1] = {x[2 * i], x[2 * i + 1]};
    res.waypoints.front() = {sx, sy};
    res.waypoints.back() = {ex, ey};
    res.times.resize(m);
    for (int i = 0; i < m; ++i) res.times[i] = std::exp(x[2 * nq + i]);
    // Boundary states actually used by the optimizer (for rebuilding MincoS3).
    res.head_pva = Eigen::Matrix3d::Zero();
    res.tail_pva = Eigen::Matrix3d::Zero();
    res.head_pva.col(0) = Eigen::Vector3d(sx, sy, 0.0);
    res.head_pva.col(1) = Eigen::Vector3d(start_vel.x(), start_vel.y(), 0.0);
    res.head_pva.col(2) = Eigen::Vector3d(start_acc.x(), start_acc.y(), 0.0);
    res.tail_pva.col(0) = Eigen::Vector3d(ex, ey, 0.0);
    res.tail_pva.col(1) = Eigen::Vector3d(end_vel.x(), end_vel.y(), 0.0);
    res.tail_pva.col(2) = Eigen::Vector3d(end_acc.x(), end_acc.y(), 0.0);
    return res;
}

}  // namespace explore
