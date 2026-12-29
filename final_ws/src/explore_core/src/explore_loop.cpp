// Own work (E2/E3): rolling closed-loop exploration.
//   E2: simple path follower on the A* polyline (default, unchanged).
//   E3: MINCO local trajectory (start = actual p, v, a; end v = a = 0) built on
//       the plan map (unknown + inflated occupied = obstacle) along the first
//       L_horizon of the global A* path, densely checked, tracked by the hw2
//       linear MPC (first control applied to the hw2 Plant).
// Truth isolation: truth is only touched through Simulator::scan() and
// aggregate evaluation methods (coverage, collision/clearance, trajectory
// truth stats for evaluation only).
#include "explore_core/explore_loop.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "explore_core/astar.hpp"
#include "explore_core/frontier.hpp"
#include "explore_core/minco_cost.hpp"
#include "explore_core/minco_s3.hpp"
#include "explore_core/mpc.hpp"
#include "explore_core/optimizer.hpp"
#include "explore_core/traj_check.hpp"

namespace explore {
namespace {

struct PathPolyline {
    std::vector<Eigen::Vector2d> pts;
    std::vector<double> cum;  // arc length at pts[i]
    double total = 0.0;
    int seg_hint = 0;
    double s_proj = 0.0;
    bool empty() const { return pts.empty(); }
};

struct Projection {
    Eigen::Vector2d proj = Eigen::Vector2d::Zero();
    Eigen::Vector2d tan = Eigen::Vector2d::Zero();
    double s = 0.0;
    double s_rem = 0.0;
};

// Closest point on the polyline to p, searched in a forward window around the
// previous progress (robot moves at most v_max*dt per step).
Projection project_path(PathPolyline& pf, const Eigen::Vector2d& p) {
    Projection out;
    if (pf.pts.empty()) return out;
    if (pf.pts.size() == 1) {
        out.proj = pf.pts[0];
        out.s = 0.0;
        out.s_rem = 0.0;
        return out;
    }
    const int nseg = static_cast<int>(pf.pts.size()) - 1;
    const int i0 = std::max(0, pf.seg_hint - 1);
    double best_d2 = std::numeric_limits<double>::infinity();
    int best_seg = i0;
    double best_s = pf.s_proj;
    Eigen::Vector2d best_q = pf.pts[0];
    Eigen::Vector2d best_t = Eigen::Vector2d::Zero();
    for (int i = i0; i < nseg; ++i) {
        if (i > pf.seg_hint && pf.cum[static_cast<size_t>(i)] > pf.s_proj + 1.0) break;
        const Eigen::Vector2d a = pf.pts[static_cast<size_t>(i)];
        const Eigen::Vector2d b = pf.pts[static_cast<size_t>(i) + 1];
        const double len = pf.cum[static_cast<size_t>(i) + 1] - pf.cum[static_cast<size_t>(i)];
        if (len <= 1e-12) continue;
        const Eigen::Vector2d t = (b - a) / len;
        const double u = std::clamp((p - a).dot(t), 0.0, len);
        const Eigen::Vector2d q = a + t * u;
        const double d2 = (p - q).squaredNorm();
        if (d2 < best_d2) {
            best_d2 = d2;
            best_seg = i;
            best_s = pf.cum[static_cast<size_t>(i)] + u;
            best_q = q;
            best_t = t;
        }
    }
    pf.seg_hint = best_seg;
    pf.s_proj = best_s;
    out.proj = best_q;
    out.tan = best_t;
    out.s = best_s;
    out.s_rem = std::max(0.0, pf.total - best_s);
    return out;
}

// Point on the polyline at arc length s (clamped to [0, total]).
Eigen::Vector2d point_at(const PathPolyline& pf, double s) {
    if (pf.pts.empty()) return Eigen::Vector2d::Zero();
    if (pf.pts.size() == 1 || s <= 0.0) return pf.pts.front();
    if (s >= pf.total) return pf.pts.back();
    auto it = std::upper_bound(pf.cum.begin(), pf.cum.end(), s);
    size_t i = static_cast<size_t>(std::max<long>(1, static_cast<long>(it - pf.cum.begin()) - 1));
    if (i >= pf.pts.size() - 1) i = pf.pts.size() - 2;
    const double seg = pf.cum[i + 1] - pf.cum[i];
    const double u = (seg > 1e-12) ? (s - pf.cum[i]) / seg : 0.0;
    return pf.pts[i] + (pf.pts[i + 1] - pf.pts[i]) * u;
}

// E3 diagnostics: unique file ids for dumped MINCO failure cases (E3_DUMP_DIR).
std::atomic<int> g_fail_case_counter{0};

}  // namespace

ExploreRunResult run_exploration(Simulator& sim, const ExploreParams& P,
                                 const std::string& log_csv_path, KnownMap* final_map) {
    ExploreRunResult res;
    res.min_clearance = std::numeric_limits<double>::infinity();

    const bool use_minco = (P.controller == ControllerType::MincoMpc);
    const bool e3_debug = std::getenv("E3_DEBUG") != nullptr;  // diagnostic prints only

    // E3_DEBUG line label: parent directory of the log path (e.g. "e3_seed1").
    std::string dbg_tag = "run";
    if (!log_csv_path.empty()) {
        const auto pos = log_csv_path.find_last_of('/');
        if (pos != std::string::npos) {
            const std::string parent = log_csv_path.substr(0, pos);
            const auto pos2 = parent.find_last_of('/');
            dbg_tag = (pos2 == std::string::npos) ? parent : parent.substr(pos2 + 1);
            if (dbg_tag.empty()) dbg_tag = "run";
        }
    }
    const std::string dtag = "[" + dbg_tag + "] ";

    KnownMap km(P.width, P.height, P.resolution, P.inflate_radius);
    GoalSelectorParams sel_params = P.selector;
    if (use_minco && P.minco_mpc.plan_fail_budget > 0) {
        sel_params.max_plan_failures_per_frontier = P.minco_mpc.plan_fail_budget;
    }
    GoalSelector selector(sel_params);

    Plant plant;
    plant.set_params(P.plant);
    plant.init(P.start_x, P.start_y);

    MpcController mpc;
    if (use_minco) {
        MpcParams mp = P.minco_mpc.mpc;
        mp.dt = P.dt_mpc;  // keep the MPC period consistent with the simulation step
        mpc.setup(mp);
    }

    const double R = sim.sensor().range;

    // Coverage denominators depend only on the truth map and the start cell.
    double denom = 0.0, denom_aux = 0.0;
    {
        const CoverageCounts cc = sim.coverage_counts(km, P.start_x, P.start_y);
        denom = static_cast<double>(cc.denom_uninflated);
        denom_aux = static_cast<double>(cc.denom_inflated);
    }
    res.denom_uninflated = static_cast<long>(denom);
    res.denom_inflated = static_cast<long>(denom_aux);

    std::ofstream log;
    if (!log_csv_path.empty()) {
        log.open(log_csv_path);
        log << "t,px,py,vx,vy,ux,uy,speed,coverage,coverage_aux,target_cluster,target_L,"
               "replan,trigger,replan_ms,truth_collision,clearance,s_rem,refx,refy,t_rel,traj_T\n";
        log << std::fixed << std::setprecision(9);
    }
    auto log_row = [&](double t, const Eigen::Vector2d& p, const Eigen::Vector2d& v,
                       const Eigen::Vector2d& u, double coverage, double coverage_aux,
                       int target_cluster, double target_L, int replan_flag,
                       const std::string& trigger, double replan_ms, bool collision,
                       double clearance, double s_rem, double refx, double refy, double t_rel,
                       double traj_T) {
        if (!log.is_open()) return;
        const double clr = std::isfinite(clearance) ? clearance : -1.0;
        log << t << "," << p.x() << "," << p.y() << "," << v.x() << "," << v.y() << "," << u.x()
            << "," << u.y() << "," << v.norm() << "," << coverage << "," << coverage_aux << ","
            << target_cluster << "," << target_L << "," << replan_flag << "," << trigger << ","
            << replan_ms << "," << (collision ? 1 : 0) << "," << clr << "," << s_rem << ","
            << refx << "," << refy << "," << t_rel << "," << traj_T << "\n";
    };

    double cov = 0.0, cov_aux = 0.0;
    long known_free = 0, known_free_aux = 0;
    auto update_coverage = [&]() {
        const CoverageCounts cc = sim.coverage_counts(km, P.start_x, P.start_y);
        cov = (denom > 0.0) ? static_cast<double>(cc.known_free) / denom : 0.0;
        cov_aux = (denom_aux > 0.0) ? static_cast<double>(cc.known_free_aux) / denom_aux : 0.0;
        known_free = cc.known_free;
        known_free_aux = cc.known_free_aux;
    };

    PathPolyline path;
    bool have_path = false;
    std::pair<int, int> target_rep_cell{-1, -1};
    int target_cluster = -1;
    double target_L = 0.0;
    bool arrived_latch = false;
    double t_last_replan = -1e9;
    double t_cov_threshold = -1.0;
    bool cov_threshold_reached = false;
    long collisions = 0;
    int consecutive_stuck = 0;
    int consecutive_failed_replans = 0;  // replans that ended without any valid plan
    int prev_blacklist_events = 0;
    double replan_sum_ms = 0.0, replan_max_ms = 0.0;
    int replans = 0;
    TriggerCounts trig;
    double flight_dist = 0.0;
    double max_speed = 0.0;
    std::string outcome;
    double end_time = 0.0;

    int replan_flag_step = 0;
    std::string trigger_step;
    double replan_ms_step = 0.0;

    // ---- E3 (MINCO + MPC) state and statistics ----
    MincoS3 traj;               // current local trajectory (used only if have_traj)
    bool have_traj = false;
    double t_traj_start = -1e9;
    double traj_T = 0.0;
    int traj_plans = 0;
    int traj_short_skips = 0;
    int minco_opt_calls = 0;
    int minco_opt_failures = 0;
    int nonconverged_accepted = 0;
    int traj_check_failures = 0;
    int check_fail_collision = 0, check_fail_velocity = 0, check_fail_accel = 0;
    int check_fail_max_coll_samples = 0;
    double check_fail_max_v = 0.0, check_fail_max_a = 0.0;
    int minco_retries = 0;
    double minco_ms_sum = 0.0, minco_ms_max = 0.0;
    int mpc_solves = 0;
    double mpc_ms_sum = 0.0, mpc_ms_max = 0.0;
    double traj_vmax = 0.0, traj_amax = 0.0;
    long traj_planmap_coll = 0;
    long traj_truth_coll = 0;
    double traj_min_truth_clr = std::numeric_limits<double>::infinity();
    double trk_sum_sq = 0.0, trk_max = 0.0;
    long trk_n = 0;

    // Build the local MINCO trajectory from the current actual (p, v, a) along
    // the global path for L_horizon, optimize, densely check on the plan map,
    // retry with larger obstacle weight on failure.
    // Returns 1 = accepted, 2 = short skip (no local traj, not a failure),
    //         0 = planning failure.
    auto build_local_traj = [&](const Eigen::Vector2d& p, const Eigen::Vector2d& v,
                                const Eigen::Vector2d& a, const KnownMap& map,
                                const PathPolyline& pf, double s0, MincoS3& out_traj,
                                double& out_T) -> int {
        const MincoMpcParams& M = P.minco_mpc;
        // Confirmed rule: remaining path <= reach_tol -> treat as arrived at
        // the target, do not generate a new local trajectory.
        if (pf.total - s0 <= P.reach_tol) {
            ++traj_short_skips;
            return 2;
        }
        const double s_max = std::min(s0 + M.l_horizon, pf.total);
        if (s_max - s0 < M.min_horizon) {
            ++traj_short_skips;
            return 2;
        }
        // Endpoint preference: farthest point along the path (within L_horizon)
        // with plan clearance >= endpoint_clearance. If no point in the window
        // satisfies it (e.g. a narrow known-free strip next to unknown cells),
        // fall back to the point of maximum clearance in the window (farthest
        // on ties) instead of collapsing the horizon.
        double s_end = s_max;
        bool found = false;
        for (double s = s_max; s >= s0 + M.min_horizon - 1e-9; s -= 0.1) {
            const Eigen::Vector2d q = point_at(pf, s);
            if (map.clearance(q.x(), q.y(), M.endpoint_clearance) >=
                M.endpoint_clearance - 1e-9) {
                s_end = s;
                found = true;
                break;
            }
        }
        if (!found) {
            double best_c = -1.0;
            s_end = s_max;
            for (double s = s0 + M.min_horizon; s <= s_max + 1e-9; s += 0.1) {
                const double ss = std::min(s, s_max);
                const Eigen::Vector2d q = point_at(pf, ss);
                const double c = map.clearance(q.x(), q.y(), M.endpoint_clearance);
                if (c >= best_c - 1e-9) {
                    best_c = c;
                    s_end = ss;
                }
            }
        }
        const Eigen::Vector2d pe = point_at(pf, s_end);

        // Initial path: actual position -> path points in (s0, s_end) -> endpoint.
        std::vector<std::array<double, 2>> init_path;
        init_path.push_back({p.x(), p.y()});
        for (size_t i = 0; i < pf.pts.size(); ++i) {
            if (pf.cum[i] > s0 + 1e-6 && pf.cum[i] < s_end - 1e-6) {
                init_path.push_back({pf.pts[i].x(), pf.pts[i].y()});
            }
        }
        init_path.push_back({pe.x(), pe.y()});

        // SDF / check grid: blocked = unknown + inflated occupied (plan map).
        GridMap gm = map.plan_grid_map();
        gm.grid = gm.plan_grid;

        CostWeights w;
        w.energy = M.w_energy;
        w.time = M.w_time;
        w.obstacle = M.w_obstacle;
        w.velocity = M.w_velocity;
        w.acceleration = M.w_acceleration;
        w.d_safe = M.d_safe;
        w.v_max = M.v_max;
        w.a_max = M.a_max;
        w.samples_per_piece = M.samples_per_piece;

        const Eigen::Vector2d zero = Eigen::Vector2d::Zero();
        for (int attempt = 0; attempt <= M.max_obstacle_retries; ++attempt) {
            const auto t0 = std::chrono::steady_clock::now();
            const OptResult orr = optimize_minco(gm, p.x(), p.y(), pe.x(), pe.y(), init_path, w,
                                                 M.opt, v, a, zero, zero);
            const auto t1 = std::chrono::steady_clock::now();
            const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            ++minco_opt_calls;
            minco_ms_sum += ms;
            minco_ms_max = std::max(minco_ms_max, ms);
            if (!orr.success) {
                ++minco_opt_failures;
                if (e3_debug) {
                    std::cerr << dtag << "OPTFAIL att=" << attempt << " ret=" << orr.ret
                              << " iters=" << orr.iterations << " evals=" << orr.evals
                              << " cost=" << orr.cost
                              << " p=(" << p.x() << "," << p.y() << ") v=(" << v.x() << ","
                              << v.y() << ") a=(" << a.x() << "," << a.y() << ") s0=" << s0
                              << " s_end=" << s_end << " pe=(" << pe.x() << "," << pe.y()
                              << ") w_obs=" << w.obstacle << "\n";
                    // ---- E3 diagnostics: cost decomposition at initial x0 and at x* ----
                    const int m = M.opt.piece_num;
                    const auto wp0 = resample_path(init_path, m);
                    if (static_cast<int>(wp0.size()) == m + 1) {
                        std::vector<std::array<double, 2>> q0(static_cast<size_t>(m - 1));
                        for (int i = 0; i < m - 1; ++i) {
                            q0[static_cast<size_t>(i)] = wp0[static_cast<size_t>(i + 1)];
                        }
                        std::vector<double> tau0(static_cast<size_t>(m));
                        double T0sum = 0.0;
                        for (int i = 0; i < m; ++i) {
                            const double d =
                                std::hypot(wp0[static_cast<size_t>(i + 1)][0] - wp0[static_cast<size_t>(i)][0],
                                           wp0[static_cast<size_t>(i + 1)][1] - wp0[static_cast<size_t>(i)][1]);
                            const double Ti = std::max(d / M.opt.v_ref, M.opt.T_min);
                            tau0[static_cast<size_t>(i)] = std::log(Ti);
                            T0sum += Ti;
                        }
                        MincoCost c0;
                        c0.setup(gm, p.x(), p.y(), pe.x(), pe.y(), w, v, a, zero, zero);
                        MincoCostDiag dg;
                        std::vector<std::array<double, 2>> gq0;
                        std::vector<double> gt0;
                        const double cost0 = c0.evaluate(q0, tau0, &gq0, &gt0, &dg);
                        double gnq = 0.0, gnt = 0.0;
                        for (const auto& g : gq0) gnq += g[0] * g[0] + g[1] * g[1];
                        for (double gt : gt0) gnt += gt * gt;
                        std::cerr << dtag << "  INIT T0sum=" << T0sum << " cost0=" << cost0
                                  << " [E=" << dg.cost_energy << " T=" << dg.cost_time
                                  << " OBS=" << dg.cost_obstacle << " V=" << dg.cost_velocity
                                  << " A=" << dg.cost_acceleration << "]"
                                  << " obst_pen=" << dg.obst_pen_samples << "/" << dg.total_samples
                                  << " max_pen=" << dg.max_obst_pen << " min_sdf=" << dg.min_sdf
                                  << " sdf(p)=" << c0.sdf().value(p.x(), p.y())
                                  << " sdf(pe)=" << c0.sdf().value(pe.x(), pe.y())
                                  << " |gq|=" << std::sqrt(gnq) << " |gtau|=" << std::sqrt(gnt)
                                  << "\n";
                    }
                    {
                        std::vector<std::array<double, 2>> qf;
                        qf.reserve(static_cast<size_t>(m - 1));
                        for (int i = 1; i < m; ++i) {
                            qf.push_back({orr.waypoints[static_cast<size_t>(i)][0],
                                          orr.waypoints[static_cast<size_t>(i)][1]});
                        }
                        std::vector<double> tauf(static_cast<size_t>(m));
                        double Tfsum = 0.0;
                        for (int i = 0; i < m; ++i) {
                            tauf[static_cast<size_t>(i)] = std::log(orr.times[static_cast<size_t>(i)]);
                            Tfsum += orr.times[static_cast<size_t>(i)];
                        }
                        MincoCost cf;
                        cf.setup(gm, p.x(), p.y(), pe.x(), pe.y(), w, v, a, zero, zero);
                        MincoCostDiag df;
                        std::vector<std::array<double, 2>> gqf;
                        std::vector<double> gtf;
                        const double costf = cf.evaluate(qf, tauf, &gqf, &gtf, &df);
                        double gnq = 0.0, gnt = 0.0;
                        for (const auto& g : gqf) gnq += g[0] * g[0] + g[1] * g[1];
                        for (double gt : gtf) gnt += gt * gt;
                        std::cerr << dtag << "  FINAL Tsum=" << Tfsum << " costf=" << costf
                                  << " [E=" << df.cost_energy << " T=" << df.cost_time
                                  << " OBS=" << df.cost_obstacle << " V=" << df.cost_velocity
                                  << " A=" << df.cost_acceleration << "]"
                                  << " obst_pen=" << df.obst_pen_samples << "/" << df.total_samples
                                  << " max_pen=" << df.max_obst_pen << " min_sdf=" << df.min_sdf
                                  << " |gq|=" << std::sqrt(gnq) << " |gtau|=" << std::sqrt(gnt)
                                  << "\n";
                    }
                }
                // E3 diagnostics: dump the failure state for offline replay (E-a..E-e).
                const char* dump_dir = std::getenv("E3_DUMP_DIR");
                if (dump_dir && dump_dir[0]) {
                    const int id = g_fail_case_counter.fetch_add(1);
                    const std::string path =
                        std::string(dump_dir) + "/fail_" + std::to_string(id) + ".txt";
                    std::ofstream f(path);
                    if (f) {
                        f << std::setprecision(17);
                        f << "ret " << orr.ret << " " << orr.iterations << " " << orr.cost << " "
                          << orr.evals << "\n";
                        f << "pva " << p.x() << " " << p.y() << " " << v.x() << " " << v.y()
                          << " " << a.x() << " " << a.y() << "\n";
                        f << "geom " << s0 << " " << s_end << " " << pe.x() << " " << pe.y()
                          << "\n";
                        f << "weights " << w.energy << " " << w.time << " " << w.obstacle << " "
                          << w.velocity << " " << w.acceleration << " " << w.d_safe << " "
                          << w.v_max << " " << w.a_max << " " << w.samples_per_piece << " "
                          << (w.boundary_obstacle ? 1 : 0) << "\n";
                        f << "opt " << M.opt.piece_num << " " << M.opt.v_ref << " "
                          << M.opt.T_min << " " << M.opt.mem_size << " " << M.opt.past << " "
                          << M.opt.max_iterations << " " << M.opt.max_linesearch << " "
                          << M.opt.delta << " " << M.opt.g_epsilon << " " << M.opt.min_step
                          << "\n";
                        f << "map " << map.width() << " " << map.height() << " "
                          << map.resolution() << " " << map.inflate_cells() << " " << map.rows()
                          << " " << map.cols() << "\n";
                        f << "states\n";
                        for (int r = 0; r < map.rows(); ++r) {
                            for (int c = 0; c < map.cols(); ++c) {
                                f << static_cast<int>(map.state(r, c))
                                  << (c + 1 == map.cols() ? '\n' : ' ');
                            }
                        }
                        f << "path " << init_path.size() << "\n";
                        for (const auto& pt : init_path) f << pt[0] << " " << pt[1] << "\n";
                    }
                }
            }
            // E3 (confirmed 2026-12-29): acceptance is decided by the dense
            // post-check regardless of the optimizer return code; non-converged
            // solutions that pass the check are accepted and counted.
            // Robustness (2026-12-29): reject non-finite / absurd optimizer
            // output before building the trajectory (diverging line searches
            // can leave NaN or overflowing times).
            {
                bool params_ok = true;
                double tsum = 0.0;
                for (double tt : orr.times) {
                    if (!std::isfinite(tt) || tt <= 1e-9 || tt > 1e4) {
                        params_ok = false;
                        break;
                    }
                    tsum += tt;
                }
                if (!std::isfinite(tsum) || tsum > 1e4) params_ok = false;
                for (const auto& q : orr.waypoints) {
                    if (!std::isfinite(q[0]) || !std::isfinite(q[1])) {
                        params_ok = false;
                        break;
                    }
                }
                if (!orr.head_pva.allFinite() || !orr.tail_pva.allFinite()) params_ok = false;
                if (!params_ok) {
                    ++traj_check_failures;
                    if (e3_debug) {
                        std::cerr << dtag << "REJECT_NONFINITE att=" << attempt
                                  << " ret=" << orr.ret << " iters=" << orr.iterations
                                  << " cost=" << orr.cost << " s0=" << s0
                                  << " s_end=" << s_end << "\n";
                    }
                    if (attempt < M.max_obstacle_retries) {
                        w.obstacle *= M.obstacle_retry_factor;
                        ++minco_retries;
                    }
                    continue;
                }
            }
            MincoS3 cand;
            std::vector<std::pair<double, double>> wps;
            wps.reserve(orr.waypoints.size());
            for (const auto& q : orr.waypoints) wps.emplace_back(q[0], q[1]);
            cand.build(wps, orr.times, orr.head_pva, orr.tail_pva);
            const TrajCheck tc = check_trajectory(gm, cand, M.check_dt, nullptr);
            const bool pass = (tc.collision_samples == 0 &&
                               tc.v_max <= M.v_max * M.check_v_tol + 1e-9 &&
                               tc.a_max <= M.a_max * M.check_a_tol + 1e-9);
            if (e3_debug && !pass) {
                std::cerr << dtag << "CHKFAIL att=" << attempt << " coll="
                          << tc.collision_samples
                          << " vmax=" << tc.v_max << " amax=" << tc.a_max
                          << " T=" << cand.total_time() << " ret=" << orr.ret
                          << " iters=" << orr.iterations << " cost=" << orr.cost << " p=("
                          << p.x() << "," << p.y() << ") v=(" << v.x() << "," << v.y() << ") a=("
                          << a.x() << "," << a.y() << ") s0=" << s0 << " s_end=" << s_end
                          << " pe=(" << pe.x() << "," << pe.y() << ") w_obs=" << w.obstacle
                          << " npath=" << init_path.size() << "\n";
                Sdf sdf_dbg;
                sdf_dbg.build(gm);
                int printed = 0;
                double min_sdf = 1e9;
                for (double tt = 0.0; tt <= cand.total_time(); tt += 0.05) {
                    const Eigen::Vector2d q = cand.eval(tt, 0);
                    const double sd = sdf_dbg.value(q.x(), q.y());
                    min_sdf = std::min(min_sdf, sd);
                    const auto rc = gm.world_to_grid(q.x(), q.y());
                    const bool inb = rc.first >= 0 && rc.first < gm.rows && rc.second >= 0 &&
                                     rc.second < gm.cols;
                    const int gval = inb ? gm.grid[static_cast<size_t>(rc.first) * gm.cols +
                                                  static_cast<size_t>(rc.second)]
                                         : -1;
                    if (gval != 0 && printed < 6) {
                        std::cerr << dtag << "   collsample t=" << tt << " q=(" << q.x()
                                  << "," << q.y() << ") cell=(" << rc.first << ","
                                  << rc.second << ") grid="
                                  << gval << " sdf=" << sd << "\n";
                        ++printed;
                    }
                }
                std::cerr << dtag << "   min_sdf_over_traj=" << min_sdf << " start_sdf="
                          << sdf_dbg.value(p.x(), p.y()) << " end_sdf="
                          << sdf_dbg.value(pe.x(), pe.y()) << "\n";
            }
            if (pass) {
                if (!orr.success) ++nonconverged_accepted;
                if (e3_debug) {
                    std::cerr << dtag << "ACCEPT att=" << attempt << " T=" << cand.total_time()
                              << " ret=" << orr.ret << " iters=" << orr.iterations
                              << " cost=" << orr.cost << " vmax=" << tc.v_max
                              << " amax=" << tc.a_max << " s0=" << s0 << " s_end=" << s_end
                              << " nonconv=" << (orr.success ? 0 : 1) << "\n";
                }
                out_traj.build(wps, orr.times, orr.head_pva, orr.tail_pva);
                out_T = out_traj.total_time();
                ++traj_plans;
                traj_vmax = std::max(traj_vmax, tc.v_max);
                traj_amax = std::max(traj_amax, tc.a_max);
                traj_planmap_coll += tc.collision_samples;
                // Truth-map check for E3 verification only (aggregate method;
                // never used to accept/reject the trajectory).
                const double T = out_T;
                const int ns = std::max(1, static_cast<int>(std::ceil(T / M.check_dt)));
                std::vector<std::pair<double, double>> pts;
                pts.reserve(static_cast<size_t>(ns) + 1);
                for (int k = 0; k <= ns; ++k) {
                    const double tt = std::min(static_cast<double>(k) * M.check_dt, T);
                    const Eigen::Vector2d q = out_traj.eval(tt, 0);
                    pts.emplace_back(q.x(), q.y());
                }
                const auto ts = sim.trajectory_truth_stats(pts);
                traj_truth_coll += ts.collision_samples;
                if (std::isfinite(ts.min_clearance)) {
                    traj_min_truth_clr = std::min(traj_min_truth_clr, ts.min_clearance);
                }
                return 1;
            }
            ++traj_check_failures;
            if (tc.collision_samples > 0) ++check_fail_collision;
            if (tc.v_max > M.v_max * M.check_v_tol + 1e-9) ++check_fail_velocity;
            if (tc.a_max > M.a_max * M.check_a_tol + 1e-9) ++check_fail_accel;
            check_fail_max_coll_samples =
                std::max(check_fail_max_coll_samples, tc.collision_samples);
            check_fail_max_v = std::max(check_fail_max_v, tc.v_max);
            check_fail_max_a = std::max(check_fail_max_a, tc.a_max);
            if (attempt < M.max_obstacle_retries) {
                w.obstacle *= M.obstacle_retry_factor;
                ++minco_retries;
            }
        }
        return 0;
    };

    auto do_replan = [&](double t, const std::string& cause) -> std::string {
        const auto w0 = std::chrono::steady_clock::now();
        const Eigen::Vector2d p = plant.position();
        const Eigen::Vector2d v = plant.velocity();
        const auto robot_rc = km.world_to_grid(p.x(), p.y());

        // Sensor update in sync with the replan cycle.
        sim.scan(p.x(), p.y(), km);
        km.refresh_planning();
        update_coverage();
        if (!cov_threshold_reached && cov >= P.coverage_threshold - 1e-12) {
            cov_threshold_reached = true;
            t_cov_threshold = t;
        }

        // Event 1: does the remaining old plan conflict with the fresh map?
        bool conflict = false;
        if (use_minco && have_traj) {
            const double t_rel = std::max(0.0, t - t_traj_start);
            for (double tt = t_rel; tt <= traj_T + 1e-9; tt += P.minco_mpc.check_dt) {
                const Eigen::Vector2d q = traj.eval(std::min(tt, traj_T), 0);
                const auto rc = km.world_to_grid(q.x(), q.y());
                if (!km.passable(rc.first, rc.second)) {
                    conflict = true;
                    break;
                }
            }
        } else if (have_path) {
            for (size_t i = static_cast<size_t>(std::max(0, path.seg_hint));
                 i < path.pts.size(); ++i) {
                const auto rc = km.world_to_grid(path.pts[i].x(), path.pts[i].y());
                if (!km.passable(rc.first, rc.second)) {
                    conflict = true;
                    break;
                }
            }
        }

        std::string outcome_here;
        int plan_failed_this = 0;
        bool target_lost_this = false;
        if (cov_threshold_reached) {
            outcome_here = "coverage_threshold";
            have_traj = false;
        } else {
            bool first_selection = true;
            for (int attempt = 0; attempt < 32; ++attempt) {
                const SelectionResult sel = selector.select(km, robot_rc, t, R);
                if (first_selection && sel.target_lost) target_lost_this = true;
                first_selection = false;
                if (sel.has_target) {
                    const AstarResult ar =
                        astar(km.plan_grid_map(), robot_rc, sel.target.cluster.rep_cell);
                    if (ar.found) {
                        path.pts.clear();
                        for (const auto& rc : ar.path) {
                            path.pts.emplace_back((rc.second + 0.5) * P.resolution,
                                                  (rc.first + 0.5) * P.resolution);
                        }
                        path.cum.assign(path.pts.size(), 0.0);
                        for (size_t i = 1; i < path.pts.size(); ++i) {
                            path.cum[i] =
                                path.cum[i - 1] + (path.pts[i] - path.pts[i - 1]).norm();
                        }
                        path.total = path.cum.back();
                        path.seg_hint = 0;
                        path.s_proj = 0.0;

                        bool local_ok = true;
                        if (use_minco) {
                            const Projection pr0 = project_path(path, p);
                            const int lr = build_local_traj(p, v, plant.accel_actual(), km,
                                                            path, pr0.s, traj, traj_T);
                            if (lr == 1) {
                                t_traj_start = t;
                                have_traj = true;
                            } else if (lr == 2) {
                                have_traj = false;  // remaining path too short: hover
                            } else {
                                local_ok = false;
                                have_traj = false;
                            }
                        }
                        if (!local_ok) {
                            // MINCO failed after retries: clear any stale plan
                            // (have_traj is already false; have_path cleared so
                            // the robot hovers), charge the target and retry.
                            have_path = false;
                            target_rep_cell = {-1, -1};
                            target_cluster = -1;
                            target_L = 0.0;
                            arrived_latch = false;
                            selector.report_plan_failure(t);
                            ++plan_failed_this;
                            ++res.plan_failure_events;
                            continue;
                        }
                        const bool same_rep = (sel.target.cluster.rep_cell == target_rep_cell);
                        arrived_latch = (cause == "reached_goal") && same_rep;
                        target_rep_cell = sel.target.cluster.rep_cell;
                        target_cluster = sel.target.cluster.id;
                        target_L = sel.target.L;
                        have_path = true;
                        break;
                    }
                    // A* failed for this reachable target: blacklist it and retry.
                    selector.report_plan_failure(t);
                    ++plan_failed_this;
                    ++res.plan_failure_events;
                    continue;
                }
                // No target.
                have_path = false;
                have_traj = false;
                target_cluster = -1;
                target_L = 0.0;
                arrived_latch = false;
                if (sel.candidates.empty() && !sel.blacklisted_event &&
                    sel.blacklisted_skipped == 0) {
                    if (sel.unplannable_skipped > 0) {
                        // Only permanently unplannable frontiers remain: this is
                        // a planning-failure outcome, not a natural "no frontier".
                        outcome_here = "plan_failures";
                    } else {
                        outcome_here = "no_frontier";
                    }
                }
                break;  // else: hover until a blacklist expires / periodic retry
            }
        }

        // Count blacklist events produced by the selection calls above.
        {
            const auto& bl = selector.blacklist_history();
            for (int i = prev_blacklist_events; i < static_cast<int>(bl.size()); ++i) {
                if (bl[i].reason == "stuck") ++consecutive_stuck;
            }
            prev_blacklist_events = static_cast<int>(bl.size());
        }
        if (cause == "reached_goal") consecutive_stuck = 0;  // progress

        if (outcome_here.empty()) {
            // "plan_failures" = max_consecutive_plan_fail consecutive replans
            // ended without a valid plan. Between two failed replans the robot
            // hovers (MPC brakes to rest; task_spec 4.8 event 4), so a failure
            // caused by the current kinematic state can resolve itself.
            const bool plan_ok = have_path && (!use_minco || have_traj);
            if (plan_ok) {
                consecutive_failed_replans = 0;
            } else if (plan_failed_this > 0) {
                ++consecutive_failed_replans;
            }
            if (consecutive_failed_replans >= P.max_consecutive_plan_fail) {
                outcome_here = "plan_failures";
            } else if (consecutive_stuck >= P.max_consecutive_stuck) {
                outcome_here = "stuck";
            }
        }

        // Trigger reason statistics.
        std::string trigger;
        if (cause == "reached_goal") {
            trigger = "reached_goal";
        } else if (plan_failed_this) {
            trigger = "plan_failure";
        } else if (conflict) {
            trigger = "path_conflict";
        } else if (target_lost_this) {
            trigger = "target_lost";
        } else if (cause == "traj_end") {
            trigger = "traj_end";
        } else {
            trigger = "periodic";
        }
        if (trigger == "reached_goal") {
            ++trig.reached_goal;
        } else if (trigger == "plan_failure") {
            ++trig.plan_failure;
        } else if (trigger == "path_conflict") {
            ++trig.path_conflict;
        } else if (trigger == "target_lost") {
            ++trig.target_lost;
        } else if (trigger == "traj_end") {
            ++trig.traj_end;
        } else {
            ++trig.periodic;
        }
        ++replans;

        const auto w1 = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(w1 - w0).count();
        replan_sum_ms += ms;
        replan_max_ms = std::max(replan_max_ms, ms);
        replan_flag_step = 1;
        trigger_step = trigger;
        replan_ms_step = ms;
        return outcome_here;
    };

    // ---- E5 snapshot dump (plotting/records only; disabled unless E5_SNAP_DIR) ----
    // Set E5_SNAP_DIR=<dir> and E5_SNAP_TIMES="t1,t2,..." (simulation seconds).
    // At the first control step with t >= ti the planning state (known map,
    // frontier clusters, current target, global A* path, local MINCO
    // trajectory, robot pose) is written to <dir>/snap_<k>.txt. Read-only with
    // respect to the simulation: no planner/controller state is modified, and
    // nothing happens when the environment variables are unset.
    std::string e5_snap_dir;
    std::vector<double> e5_snap_times;
    size_t e5_snap_next = 0;
    if (const char* d = std::getenv("E5_SNAP_DIR")) {
        e5_snap_dir = d;
        if (const char* ts = std::getenv("E5_SNAP_TIMES")) {
            std::stringstream ss(ts);
            std::string item;
            while (std::getline(ss, item, ',')) {
                if (!item.empty()) e5_snap_times.push_back(std::stod(item));
            }
            std::sort(e5_snap_times.begin(), e5_snap_times.end());
        }
        if (!e5_snap_dir.empty() && !e5_snap_times.empty()) {
            std::error_code ec;
            std::filesystem::create_directories(e5_snap_dir, ec);
        }
    }
    auto dump_snapshot = [&](size_t k, double t, const Eigen::Vector2d& p,
                             const Eigen::Vector2d& v) {
        const std::string snap_path = e5_snap_dir + "/snap_" + std::to_string(k) + ".txt";
        std::ofstream f(snap_path);
        if (!f) return;
        f << std::fixed << std::setprecision(9);
        f << "snap_index " << k << "\n";
        f << "requested_t " << e5_snap_times[k] << "\n";
        f << "t " << t << "\n";
        f << "pos " << p.x() << " " << p.y() << "\n";
        f << "vel " << v.x() << " " << v.y() << "\n";
        f << "cov " << cov << " " << cov_aux << "\n";
        f << "target_cluster " << target_cluster << "\n";
        f << "target_L " << target_L << "\n";
        f << "target_rep_cell " << target_rep_cell.first << " " << target_rep_cell.second
          << "\n";
        // Known map (0 UNKNOWN / 1 FREE / 2 OCCUPIED), row-major.
        f << "map " << km.rows() << " " << km.cols() << " " << km.resolution() << "\n";
        for (int r = 0; r < km.rows(); ++r) {
            std::string row;
            row.reserve(static_cast<size_t>(km.cols()));
            for (int c = 0; c < km.cols(); ++c) {
                row.push_back(static_cast<char>('0' + static_cast<int>(km.state(r, c))));
            }
            f << row << "\n";
        }
        // Global A* path (current plan).
        if (have_path) {
            f << "npath " << path.pts.size() << "\n";
            for (const auto& q : path.pts) f << "path " << q.x() << " " << q.y() << "\n";
        } else {
            f << "npath 0\n";
        }
        // Local MINCO trajectory (remaining part from t_rel).
        if (have_traj && use_minco) {
            const double t_rel = std::clamp(t - t_traj_start, 0.0, traj_T);
            const double dt = 0.02;
            const int ns = std::max(1, static_cast<int>(std::ceil((traj_T - t_rel) / dt)));
            f << "traj " << t_rel << " " << traj_T << " " << (ns + 1) << "\n";
            for (int i = 0; i <= ns; ++i) {
                const double tt = std::min(t_rel + i * dt, traj_T);
                const Eigen::Vector2d q = traj.eval(tt, 0);
                f << "traj_pt " << q.x() << " " << q.y() << "\n";
            }
        } else {
            f << "traj 0 0 0\n";
        }
        // Frontier clusters at this instant (same detector as the selector).
        const auto rc = km.world_to_grid(p.x(), p.y());
        const auto clusters = detect_frontiers(km, rc, P.selector.min_frontier_size, nullptr);
        f << "nclusters " << clusters.size() << "\n";
        for (const auto& cl : clusters) {
            f << "cluster " << cl.id << " " << cl.size() << " " << cl.rep_x << " " << cl.rep_y
              << " " << cl.centroid_x << " " << cl.centroid_y << "\n";
            for (const auto& cell : cl.cells) {
                f << "cell " << (cell.second + 0.5) * P.resolution << " "
                  << (cell.first + 0.5) * P.resolution << "\n";
            }
        }
    };

    // ------------------------- main loop -------------------------
    double t = 0.0;
    res.track.reserve(8192);
    while (true) {
        replan_flag_step = 0;
        trigger_step.clear();
        replan_ms_step = 0.0;

        const Eigen::Vector2d p = plant.position();
        const Eigen::Vector2d v = plant.velocity();

        const bool hit = sim.truth_occupied_at(p.x(), p.y());
        if (hit) ++collisions;
        const double clr = sim.min_distance_to_truth_obstacle(p.x(), p.y());
        res.min_clearance = std::min(res.min_clearance, clr);
        max_speed = std::max(max_speed, v.norm());

        Projection proj;
        if (have_path) proj = project_path(path, p);

        std::string cause;
        if (t - t_last_replan >= P.t_replan - 1e-9) {
            cause = "periodic";
        } else if (have_path && !arrived_latch && proj.s_rem <= P.reach_tol &&
                   (t - t_last_replan >= P.min_replan_gap - 1e-9)) {
            cause = "reached_goal";
        } else if (use_minco && have_traj && !arrived_latch &&
                   (t - t_traj_start >= traj_T - 1e-9) &&
                   (t - t_last_replan >= P.min_replan_gap - 1e-9)) {
            cause = "traj_end";
        }

        std::string outcome_now;
        if (!cause.empty()) {
            outcome_now = do_replan(t, cause);
            t_last_replan = t;
            if (have_path) proj = project_path(path, p);  // new path at the current position
        }

        double s_rem_log = 0.0;
        if (have_path) s_rem_log = proj.s_rem;

        Eigen::Vector2d u = Eigen::Vector2d::Zero();
        Eigen::Vector2d ref_log = Eigen::Vector2d::Zero();
        double t_rel_log = 0.0;
        double traj_T_log = 0.0;

        if (use_minco) {
            const int N = mpc.params().horizon;
            std::vector<Eigen::Vector4d> ref(static_cast<size_t>(N) + 1);
            if (have_traj) {
                const double t_rel = std::clamp(t - t_traj_start, 0.0, traj_T);
                t_rel_log = t_rel;
                traj_T_log = traj_T;
                for (int i = 0; i <= N; ++i) {
                    const double tt = std::min(t_rel + i * P.dt_mpc, traj_T);
                    const Eigen::Vector2d q = traj.eval(tt, 0);
                    Eigen::Vector2d vv = Eigen::Vector2d::Zero();
                    if (tt < traj_T - 1e-12) vv = traj.eval(tt, 1);
                    ref[static_cast<size_t>(i)] =
                        Eigen::Vector4d(q.x(), q.y(), vv.x(), vv.y());
                }
                ref_log = ref[0].head<2>();
                const double err = (p - ref_log).norm();
                trk_sum_sq += err * err;
                ++trk_n;
                trk_max = std::max(trk_max, err);
            } else {
                // Hover fallback: no valid local trajectory -> brake and hold.
                for (int i = 0; i <= N; ++i) {
                    ref[static_cast<size_t>(i)] = Eigen::Vector4d(p.x(), p.y(), 0.0, 0.0);
                }
                ref_log = p;
            }
            u = mpc.solve(plant.state(), ref);
            ++mpc_solves;
            const double mms = mpc.last_solve_ms();
            mpc_ms_sum += mms;
            mpc_ms_max = std::max(mpc_ms_max, mms);
        } else {
            Eigen::Vector2d v_des = Eigen::Vector2d::Zero();
            if (have_path) {
                const double s_stop = std::max(path.total - P.stop_margin, 0.0);
                double v_s = 0.0;
                if (proj.s < s_stop) {
                    v_s = std::min(P.v_max, std::sqrt(2.0 * P.a_dec * (s_stop - proj.s)));
                }
                // Safety governor: slow down near non-passable planning-map cells
                // (unknown cells or inflated known obstacles).
                const double plan_clr = km.clearance(p.x(), p.y(), P.clearance_range);
                v_s = std::min(v_s, P.k_clear * plan_clr);
                const Eigen::Vector2d n(-proj.tan.y(), proj.tan.x());
                const double e_perp = (p - proj.proj).dot(n);
                v_des = proj.tan * v_s + n * (-P.k_ct * e_perp);
                const double vn = v_des.norm();
                if (vn > P.v_max) v_des *= P.v_max / vn;
            }
            u = P.k_v * (v_des - v) + P.plant.k_drag * v;
            const double un = u.norm();
            if (un > P.u_max) u *= P.u_max / un;
        }

        log_row(t, p, v, u, cov, cov_aux, target_cluster, target_L, replan_flag_step, trigger_step,
                replan_ms_step, hit, clr, s_rem_log, ref_log.x(), ref_log.y(), t_rel_log,
                traj_T_log);
        res.track.push_back({t, p.x(), p.y(), v.x(), v.y(), cov});

        if (!e5_snap_dir.empty() && e5_snap_next < e5_snap_times.size() &&
            t >= e5_snap_times[e5_snap_next] - 1e-9) {
            dump_snapshot(e5_snap_next, t, p, v);
            ++e5_snap_next;
        }

        if (!outcome_now.empty()) {
            outcome = outcome_now;
            end_time = t;
            break;
        }

        const Eigen::Vector2d p_old = p;
        plant.step(u, P.dt_mpc);
        flight_dist += (plant.position() - p_old).norm();
        t += P.dt_mpc;

        if (t >= P.timeout - 1e-9) {
            const Eigen::Vector2d pe = plant.position();
            const Eigen::Vector2d ve = plant.velocity();
            const bool hite = sim.truth_occupied_at(pe.x(), pe.y());
            if (hite) ++collisions;
            const double clre = sim.min_distance_to_truth_obstacle(pe.x(), pe.y());
            res.min_clearance = std::min(res.min_clearance, clre);
            max_speed = std::max(max_speed, ve.norm());
            log_row(t, pe, ve, Eigen::Vector2d::Zero(), cov, cov_aux, target_cluster, target_L, 0,
                    "", 0.0, hite, clre, 0.0, 0.0, 0.0, 0.0, 0.0);
            res.track.push_back({t, pe.x(), pe.y(), ve.x(), ve.y(), cov});
            outcome = "timeout";
            end_time = t;
            break;
        }
    }

    res.outcome = outcome;
    res.end_time = end_time;
    res.coverage = cov;
    res.coverage_aux = cov_aux;
    res.known_free = known_free;
    res.known_free_aux = known_free_aux;
    res.flight_distance = flight_dist;
    res.collisions = collisions;
    res.replans = replans;
    res.triggers = trig;
    res.replan_ms_mean = (replans > 0) ? replan_sum_ms / static_cast<double>(replans) : 0.0;
    res.replan_ms_max = replan_max_ms;
    res.target_switches = selector.switch_count();
    res.blacklist_count = selector.blacklist_count();
    res.stuck_blacklist_events = 0;
    for (const auto& ev : selector.blacklist_history()) {
        if (ev.reason == "stuck") ++res.stuck_blacklist_events;
    }
    res.max_speed = max_speed;
    res.coverage_threshold_reached = cov_threshold_reached;
    res.t_coverage_threshold = t_cov_threshold;
    res.success =
        (outcome == "no_frontier" || outcome == "coverage_threshold") && collisions == 0;
    // E3 statistics.
    res.traj_plans = traj_plans;
    res.traj_short_skips = traj_short_skips;
    res.minco_opt_calls = minco_opt_calls;
    res.minco_opt_failures = minco_opt_failures;
    res.nonconverged_accepted = nonconverged_accepted;
    res.traj_check_failures = traj_check_failures;
    res.check_fail_collision = check_fail_collision;
    res.check_fail_velocity = check_fail_velocity;
    res.check_fail_accel = check_fail_accel;
    res.check_fail_max_coll_samples = check_fail_max_coll_samples;
    res.check_fail_max_v = check_fail_max_v;
    res.check_fail_max_a = check_fail_max_a;
    res.minco_retries = minco_retries;
    res.minco_ms_mean = (minco_opt_calls > 0) ? minco_ms_sum / static_cast<double>(minco_opt_calls) : 0.0;
    res.minco_ms_max = minco_ms_max;
    res.mpc_solves = mpc_solves;
    res.mpc_ms_mean = (mpc_solves > 0) ? mpc_ms_sum / static_cast<double>(mpc_solves) : 0.0;
    res.mpc_ms_max = mpc_ms_max;
    res.traj_vmax = traj_vmax;
    res.traj_amax = traj_amax;
    res.traj_planmap_collision_samples = traj_planmap_coll;
    res.traj_truth_collision_samples = traj_truth_coll;
    res.traj_min_truth_clearance =
        std::isfinite(traj_min_truth_clr) ? traj_min_truth_clr : -1.0;
    res.track_err_rmse = (trk_n > 0) ? std::sqrt(trk_sum_sq / static_cast<double>(trk_n)) : 0.0;
    res.track_err_max = trk_max;
    if (final_map) *final_map = km;
    return res;
}

}  // namespace explore
