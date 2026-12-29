// E3 verification: rolling closed-loop exploration with MINCO local trajectory
// + hw2 MPC tracking (actual state integrated by the hw2 Plant; truth only
// inside Simulator).
// Gates (docs/task_spec.md section 9, E3; parameters confirmed 2026-12-28):
//   G1  local trajectories collision-free on the plan map AND on the truth map
//       (aggregate evaluation only), across all runs
//   G2  MPC states driven by the Plant: logged u sequence replayed through
//       Plant::step matches logged px/py/vx/vy exactly; |u| <= u_max
//   G3  the 6 seeds that E2 solved are rerun under E3 and compared with the E2
//       baseline (out/e2/e2_summary.csv); successes and failures both reported
//   T1  (extra) fast SDF EDT equals the brute-force cell-grid EDT
// Outputs: out/runs/e3_<tag>/{config.json, log.csv, metrics.json, coverage.svg,
//          final_map.svg}; out/e3/{e3_summary.csv, e3_gates.csv,
//          e3_compare_E2.csv}.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "explore_core/explore_loop.hpp"
#include "explore_core/known_map.hpp"
#include "explore_core/minco_cost.hpp"
#include "explore_core/mpc.hpp"
#include "explore_core/optimizer.hpp"
#include "explore_core/plant.hpp"
#include "explore_core/sdf.hpp"
#include "explore_core/simulator.hpp"

namespace fs = std::filesystem;
using explore::ControllerType;
using explore::ExploreParams;
using explore::ExploreRunResult;
using explore::GoalSelectorParams;
using explore::KnownMap;
using explore::MincoMpcParams;
using explore::MpcParams;
using explore::OptOptions;
using explore::Plant;
using explore::PlantParams;
using explore::SensorConfig;
using explore::Simulator;

namespace {

std::string json_num(double v) {
    if (!std::isfinite(v)) return "null";
    std::ostringstream os;
    os << std::setprecision(9) << v;
    return os.str();
}
std::string json_bool(bool b) { return b ? "true" : "false"; }

bool write_config_json(const std::string& path, const std::string& tag, int seed, double density,
                       const SensorConfig& sensor, const ExploreParams& P) {
    std::ofstream f(path);
    if (!f) return false;
    const GoalSelectorParams& S = P.selector;
    const MincoMpcParams& M = P.minco_mpc;
    f << "{\n";
    f << "  \"tag\": \"" << tag << "\",\n";
    f << "  \"seed\": " << seed << ",\n";
    f << "  \"density\": " << density << ",\n";
    f << "  \"controller\": \"minco_mpc\",\n";
    f << "  \"world\": {\"width\": " << P.width << ", \"height\": " << P.height
      << ", \"resolution\": " << P.resolution << ", \"inflate_radius\": " << P.inflate_radius
      << ", \"start\": [" << P.start_x << ", " << P.start_y << "]},\n";
    f << "  \"sensor\": {\"range\": " << sensor.range << ", \"num_rays\": " << sensor.num_rays
      << ", \"noise\": 0, \"sync\": \"t_replan\"},\n";
    f << "  \"timing\": {\"dt_mpc\": " << P.dt_mpc << ", \"t_replan\": " << P.t_replan
      << ", \"min_replan_gap\": " << P.min_replan_gap << "},\n";
    f << "  \"termination\": {\"coverage_threshold\": " << P.coverage_threshold
      << ", \"timeout\": " << P.timeout << "},\n";
    f << "  \"failure_handling\": {\"max_consecutive_stuck\": " << P.max_consecutive_stuck
      << ", \"max_consecutive_plan_fail\": " << P.max_consecutive_plan_fail
      << ", \"plan_fail_budget_per_frontier\": " << M.plan_fail_budget
      << ", \"nonconverged_accepted_if_postcheck_passes\": true},\n";
    f << "  \"selector\": {\"lambda\": " << S.lambda << ", \"hysteresis\": " << S.hysteresis
      << ", \"t_stuck\": " << S.t_stuck << ", \"blacklist_duration\": " << S.blacklist_duration
      << ", \"min_frontier_size\": " << S.min_frontier_size
      << ", \"progress_eps\": " << S.progress_eps << "},\n";
    f << "  \"plant\": {\"k_drag\": " << P.plant.k_drag << ", \"tau_lag\": " << P.plant.tau_lag
      << ", \"dt_sub\": " << P.plant.dt_sub << "},\n";
    f << "  \"minco_mpc\": {\n";
    f << "    \"l_horizon\": " << M.l_horizon << ", \"endpoint_clearance\": "
      << M.endpoint_clearance << ", \"min_horizon\": " << M.min_horizon
      << ", \"reach_tol\": " << P.reach_tol << ",\n";
    f << "    \"weights\": {\"energy\": " << M.w_energy << ", \"time\": " << M.w_time
      << ", \"obstacle\": " << M.w_obstacle << ", \"velocity\": " << M.w_velocity
      << ", \"acceleration\": " << M.w_acceleration << ", \"d_safe\": " << M.d_safe
      << ", \"v_max\": " << M.v_max << ", \"a_max\": " << M.a_max
      << ", \"samples_per_piece\": " << M.samples_per_piece
      << ", \"boundary_obstacle\": true},\n";
    f << "    \"opt\": {\"piece_num\": " << M.opt.piece_num << ", \"v_ref\": " << M.opt.v_ref
      << ", \"T_min\": " << M.opt.T_min << ", \"mem_size\": " << M.opt.mem_size
      << ", \"past\": " << M.opt.past << ", \"max_iterations\": " << M.opt.max_iterations
      << ", \"delta\": " << M.opt.delta << ", \"g_epsilon\": " << M.opt.g_epsilon
      << ", \"min_step\": " << M.opt.min_step << "},\n";
    f << "    \"check\": {\"dt\": " << M.check_dt << ", \"v_tol\": " << M.check_v_tol
      << ", \"a_tol\": " << M.check_a_tol << "},\n";
    f << "    \"retry\": {\"max_obstacle_retries\": " << M.max_obstacle_retries
      << ", \"factor\": " << M.obstacle_retry_factor << "},\n";
    f << "    \"mpc\": {\"dt\": " << P.dt_mpc << ", \"horizon\": " << M.mpc.horizon
      << ", \"q_pos\": " << M.mpc.q_pos << ", \"q_vel\": " << M.mpc.q_vel
      << ", \"r_acc\": " << M.mpc.r_acc << ", \"u_max\": " << M.mpc.u_max
      << ", \"max_sweeps\": " << M.mpc.max_sweeps << ", \"tol\": " << M.mpc.tol << "}\n";
    f << "  }\n";
    f << "}\n";
    return true;
}

bool write_metrics_json(const std::string& path, const std::string& tag, int seed, double density,
                        const ExploreRunResult& r, long replay_bad, double max_abs_u) {
    std::ofstream f(path);
    if (!f) return false;
    f << "{\n";
    f << "  \"tag\": \"" << tag << "\",\n";
    f << "  \"seed\": " << seed << ",\n";
    f << "  \"density\": " << density << ",\n";
    f << "  \"controller\": \"minco_mpc\",\n";
    f << "  \"outcome\": \"" << r.outcome << "\",\n";
    f << "  \"success\": " << json_bool(r.success) << ",\n";
    f << "  \"coverage_threshold_reached\": " << json_bool(r.coverage_threshold_reached) << ",\n";
    f << "  \"t_coverage_threshold\": "
      << (r.coverage_threshold_reached ? json_num(r.t_coverage_threshold) : "null") << ",\n";
    f << "  \"end_time\": " << json_num(r.end_time) << ",\n";
    f << "  \"coverage\": " << json_num(r.coverage) << ",\n";
    f << "  \"coverage_aux\": " << json_num(r.coverage_aux) << ",\n";
    f << "  \"known_free\": " << r.known_free << ",\n";
    f << "  \"known_free_aux\": " << r.known_free_aux << ",\n";
    f << "  \"denom_uninflated\": " << r.denom_uninflated << ",\n";
    f << "  \"denom_inflated\": " << r.denom_inflated << ",\n";
    f << "  \"flight_distance\": " << json_num(r.flight_distance) << ",\n";
    f << "  \"collisions\": " << r.collisions << ",\n";
    f << "  \"min_clearance\": "
      << (std::isfinite(r.min_clearance) ? json_num(r.min_clearance) : "null") << ",\n";
    f << "  \"replans\": " << r.replans << ",\n";
    f << "  \"triggers\": {\"periodic\": " << r.triggers.periodic
      << ", \"reached_goal\": " << r.triggers.reached_goal
      << ", \"target_lost\": " << r.triggers.target_lost
      << ", \"path_conflict\": " << r.triggers.path_conflict
      << ", \"plan_failure\": " << r.triggers.plan_failure
      << ", \"traj_end\": " << r.triggers.traj_end << "},\n";
    f << "  \"replan_ms_mean\": " << json_num(r.replan_ms_mean) << ",\n";
    f << "  \"replan_ms_max\": " << json_num(r.replan_ms_max) << ",\n";
    f << "  \"target_switches\": " << r.target_switches << ",\n";
    f << "  \"blacklist_count\": " << r.blacklist_count << ",\n";
    f << "  \"stuck_blacklist_events\": " << r.stuck_blacklist_events << ",\n";
    f << "  \"plan_failure_events\": " << r.plan_failure_events << ",\n";
    f << "  \"max_speed\": " << json_num(r.max_speed) << ",\n";
    f << "  \"replay_bad\": " << replay_bad << ",\n";
    f << "  \"max_abs_u\": " << json_num(max_abs_u) << ",\n";
    f << "  \"traj_plans\": " << r.traj_plans << ",\n";
    f << "  \"traj_short_skips\": " << r.traj_short_skips << ",\n";
    f << "  \"minco_opt_calls\": " << r.minco_opt_calls << ",\n";
    f << "  \"minco_opt_failures\": " << r.minco_opt_failures << ",\n";
    f << "  \"nonconverged_accepted\": " << r.nonconverged_accepted << ",\n";
    f << "  \"traj_check_failures\": " << r.traj_check_failures << ",\n";
    f << "  \"minco_retries\": " << r.minco_retries << ",\n";
    f << "  \"minco_ms_mean\": " << json_num(r.minco_ms_mean) << ",\n";
    f << "  \"minco_ms_max\": " << json_num(r.minco_ms_max) << ",\n";
    f << "  \"mpc_solves\": " << r.mpc_solves << ",\n";
    f << "  \"mpc_ms_mean\": " << json_num(r.mpc_ms_mean) << ",\n";
    f << "  \"mpc_ms_max\": " << json_num(r.mpc_ms_max) << ",\n";
    f << "  \"traj_vmax\": " << json_num(r.traj_vmax) << ",\n";
    f << "  \"traj_amax\": " << json_num(r.traj_amax) << ",\n";
    f << "  \"traj_planmap_collision_samples\": " << r.traj_planmap_collision_samples << ",\n";
    f << "  \"traj_truth_collision_samples\": " << r.traj_truth_collision_samples << ",\n";
    f << "  \"traj_min_truth_clearance\": " << json_num(r.traj_min_truth_clearance) << ",\n";
    f << "  \"track_err_rmse\": " << json_num(r.track_err_rmse) << ",\n";
    f << "  \"track_err_max\": " << json_num(r.track_err_max) << "\n";
    f << "}\n";
    return true;
}

// Coverage-vs-time SVG (vector).
bool write_coverage_svg(const std::string& path, const std::string& tag, int seed,
                        const ExploreRunResult& r, double threshold) {
    const double W = 860.0, H = 440.0;
    const double ML = 70.0, MT = 44.0, MR = 30.0, MB = 55.0;
    const double pw = W - ML - MR, ph = H - MT - MB;
    const double tmax = std::max(1.0, r.end_time);
    auto X = [&](double t) { return ML + (t / tmax) * pw; };
    auto Y = [&](double c) { return MT + (1.0 - std::clamp(c, 0.0, 1.0)) * ph; };
    double step = 10.0;
    const double raw = tmax / 6.0;
    if (raw <= 1.0) step = 1.0;
    else if (raw <= 2.0) step = 2.0;
    else if (raw <= 5.0) step = 5.0;
    else if (raw <= 10.0) step = 10.0;
    else if (raw <= 20.0) step = 20.0;
    else if (raw <= 50.0) step = 50.0;
    else if (raw <= 100.0) step = 100.0;
    else step = 200.0;

    std::ofstream f(path);
    if (!f) return false;
    f.setf(std::ios::fixed);
    f.precision(2);
    f << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << W << "\" height=\"" << H
      << "\" viewBox=\"0 0 " << W << " " << H
      << "\" font-family=\"DejaVu Sans, Arial, sans-serif\">\n";
    f << "<rect x=\"0\" y=\"0\" width=\"" << W << "\" height=\"" << H << "\" fill=\"#ffffff\"/>\n";
    f << "<text x=\"" << ML << "\" y=\"20\" font-size=\"13\" font-weight=\"bold\">coverage vs time: "
      << tag << " (seed=" << seed << ")</text>\n";
    f << "<text x=\"" << ML << "\" y=\"35\" font-size=\"11\">outcome=" << r.outcome
      << " | coverage=" << r.coverage << " | end_time=" << r.end_time << " s</text>\n";
    f << "<line x1=\"" << ML << "\" y1=\"" << MT << "\" x2=\"" << ML << "\" y2=\"" << MT + ph
      << "\" stroke=\"#000000\"/>\n";
    f << "<line x1=\"" << ML << "\" y1=\"" << MT + ph << "\" x2=\"" << ML + pw << "\" y2=\""
      << MT + ph << "\" stroke=\"#000000\"/>\n";
    for (double t = 0.0; t <= tmax + 1e-9; t += step) {
        f << "<line x1=\"" << X(t) << "\" y1=\"" << MT + ph << "\" x2=\"" << X(t) << "\" y2=\""
          << MT + ph + 4 << "\" stroke=\"#000000\"/>\n";
        f << "<text x=\"" << X(t) << "\" y=\"" << MT + ph + 16
          << "\" font-size=\"10\" text-anchor=\"middle\">" << t << "</text>\n";
    }
    for (int i = 0; i <= 5; ++i) {
        const double c = i * 0.2;
        f << "<line x1=\"" << ML - 4 << "\" y1=\"" << Y(c) << "\" x2=\"" << ML << "\" y2=\""
          << Y(c) << "\" stroke=\"#000000\"/>\n";
        f << "<text x=\"" << ML - 7 << "\" y=\"" << Y(c) + 3.5
          << "\" font-size=\"10\" text-anchor=\"end\">" << c << "</text>\n";
    }
    f << "<text x=\"" << ML + pw / 2 << "\" y=\"" << H - 10
      << "\" font-size=\"11\" text-anchor=\"middle\">t [s]</text>\n";
    f << "<text x=\"16\" y=\"" << MT + ph / 2
      << "\" font-size=\"11\" text-anchor=\"middle\" transform=\"rotate(-90 16 " << MT + ph / 2
      << ")\">coverage</text>\n";
    f << "<line x1=\"" << ML << "\" y1=\"" << Y(threshold) << "\" x2=\"" << ML + pw << "\" y2=\""
      << Y(threshold) << "\" stroke=\"#d62728\" stroke-width=\"1\" stroke-dasharray=\"5,4\"/>\n";
    f << "<text x=\"" << ML + pw - 4 << "\" y=\"" << Y(threshold) - 4
      << "\" font-size=\"10\" text-anchor=\"end\" fill=\"#d62728\">threshold " << threshold
      << "</text>\n";
    if (!r.track.empty()) {
        const size_t stride = std::max<size_t>(1, r.track.size() / 1500);
        f << "<polyline fill=\"none\" stroke=\"#1f77b4\" stroke-width=\"1.8\" points=\"";
        for (size_t i = 0; i < r.track.size(); i += stride) {
            f << X(r.track[i].t) << "," << Y(r.track[i].coverage) << " ";
        }
        const auto& last = r.track.back();
        f << X(last.t) << "," << Y(last.coverage) << "\"/>\n";
    }
    f << "</svg>\n";
    return true;
}

// Final-map + trajectory SVG (vector; cells drawn as rects).
bool write_final_map_svg(const std::string& path, const std::string& tag,
                         const ExploreRunResult& r, const KnownMap& km) {
    const double W = km.width(), H = km.height(), res = km.resolution();
    const double S = 50.0, ML = 60.0, MT = 56.0, MR = 20.0, MB = 56.0;
    const double mapW = W * S, mapH = H * S;
    const double totalW = ML + mapW + MR, totalH = MT + mapH + MB;
    auto X = [&](double wx) { return ML + wx * S; };
    auto Y = [&](double wy) { return MT + (H - wy) * S; };
    std::ofstream f(path);
    if (!f) return false;
    f.setf(std::ios::fixed);
    f.precision(1);
    f << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << totalW << "\" height=\""
      << totalH << "\" viewBox=\"0 0 " << totalW << " " << totalH
      << "\" font-family=\"DejaVu Sans, Arial, sans-serif\">\n";
    f << "<rect x=\"0\" y=\"0\" width=\"" << totalW << "\" height=\"" << totalH
      << "\" fill=\"#ffffff\"/>\n";
    f << "<text x=\"" << ML << "\" y=\"18\" font-size=\"13\" font-weight=\"bold\">" << tag
      << ": final known map + actual trajectory (outcome=" << r.outcome << ", cov=" << r.coverage
      << ")</text>\n";
    for (int row = 0; row < km.rows(); ++row) {
        int c = 0;
        while (c < km.cols()) {
            const explore::CellState s = km.state(row, c);
            int c1 = c + 1;
            while (c1 < km.cols() && km.state(row, c1) == s) ++c1;
            const char* color = (s == explore::UNKNOWN) ? "#e3e3e3"
                                : (s == explore::FREE)  ? "#ffffff"
                                                        : "#262626";
            f << "<rect x=\"" << X(c * res) << "\" y=\"" << Y((row + 1) * res) << "\" width=\""
              << (c1 - c) * res * S << "\" height=\"" << res * S << "\" fill=\"" << color
              << "\"/>\n";
            c = c1;
        }
    }
    if (!r.track.empty()) {
        const size_t stride = std::max<size_t>(1, r.track.size() / 4000);
        f << "<polyline fill=\"none\" stroke=\"#1f77b4\" stroke-width=\"1.6\" points=\"";
        for (size_t i = 0; i < r.track.size(); i += stride) {
            f << X(r.track[i].x) << "," << Y(r.track[i].y) << " ";
        }
        const auto& last = r.track.back();
        f << X(last.x) << "," << Y(last.y) << "\"/>\n";
        f << "<circle cx=\"" << X(r.track.front().x) << "\" cy=\"" << Y(r.track.front().y)
          << "\" r=\"4\" fill=\"#2ca02c\" stroke=\"#000000\"/>\n";
        f << "<circle cx=\"" << X(last.x) << "\" cy=\"" << Y(last.y)
          << "\" r=\"4.5\" fill=\"#d62728\" stroke=\"#000000\"/>\n";
    }
    f << "<rect x=\"" << ML << "\" y=\"" << MT << "\" width=\"" << mapW << "\" height=\"" << mapH
      << "\" fill=\"none\" stroke=\"#000000\"/>\n";
    for (double x = 0.0; x <= W + 1e-9; x += 2.0) {
        f << "<line x1=\"" << X(x) << "\" y1=\"" << MT + mapH << "\" x2=\"" << X(x) << "\" y2=\""
          << MT + mapH + 4 << "\" stroke=\"#000000\"/>\n";
        f << "<text x=\"" << X(x) << "\" y=\"" << MT + mapH + 16
          << "\" font-size=\"10\" text-anchor=\"middle\">" << x << "</text>\n";
    }
    for (double y = 0.0; y <= H + 1e-9; y += 2.0) {
        f << "<line x1=\"" << ML - 4 << "\" y1=\"" << Y(y) << "\" x2=\"" << ML << "\" y2=\"" << Y(y)
          << "\" stroke=\"#000000\"/>\n";
        f << "<text x=\"" << ML - 7 << "\" y=\"" << Y(y) + 3.5
          << "\" font-size=\"10\" text-anchor=\"end\">" << y << "</text>\n";
    }
    f << "<text x=\"" << ML + mapW / 2 << "\" y=\"" << MT + mapH + 34
      << "\" font-size=\"11\" text-anchor=\"middle\">x [m]</text>\n";
    f << "<text x=\"14\" y=\"" << MT + mapH / 2
      << "\" font-size=\"11\" text-anchor=\"middle\" transform=\"rotate(-90 14 " << MT + mapH / 2
      << ")\">y [m]</text>\n";
    f << "</svg>\n";
    return true;
}

struct ReplayResult {
    long bad = -1;
    double max_abs_u = 0.0;
};

// Replay the logged applied controls u through Plant and compare with the
// logged actual states (same check as E2).
ReplayResult replay_check(const std::string& log_path, double dt_mpc, const PlantParams& pp) {
    ReplayResult out;
    std::ifstream f(log_path);
    if (!f) return out;
    struct Row {
        double t, px, py, vx, vy, ux, uy;
    };
    std::vector<Row> rows;
    std::string line;
    std::getline(f, line);
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        std::vector<std::string> cols;
        std::stringstream ss(line);
        std::string item;
        while (std::getline(ss, item, ',')) cols.push_back(item);
        if (cols.size() < 8) continue;
        rows.push_back({std::stod(cols[0]), std::stod(cols[1]), std::stod(cols[2]),
                        std::stod(cols[3]), std::stod(cols[4]), std::stod(cols[5]),
                        std::stod(cols[6])});
    }
    if (rows.empty()) return out;
    Plant plant;
    plant.set_params(pp);
    plant.init(rows[0].px, rows[0].py);
    long bad = 0;
    for (size_t i = 0; i < rows.size(); ++i) {
        const auto st = plant.state();
        if (std::hypot(st(0) - rows[i].px, st(1) - rows[i].py) > 1e-5 ||
            std::hypot(st(2) - rows[i].vx, st(3) - rows[i].vy) > 1e-5) {
            ++bad;
        }
        out.max_abs_u = std::max(out.max_abs_u, std::max(std::abs(rows[i].ux),
                                                          std::abs(rows[i].uy)));
        if (i + 1 < rows.size()) {
            plant.step(Eigen::Vector2d(rows[i].ux, rows[i].uy), dt_mpc);
        }
    }
    out.bad = bad;
    return out;
}

// T1: compare the fast separable SDF against a brute-force cell-grid EDT.
// Returns the max absolute discrepancy at all cell centres [m].
double sdf_equivalence_check(int* n_cells, int* n_blocked) {
    Simulator sim(1, 0.12, SensorConfig());
    KnownMap km(20.0, 10.0, 0.2, 0.4);
    sim.scan(1.5, 1.5, km);
    km.refresh_planning();
    explore::GridMap gm = km.plan_grid_map();
    gm.grid = gm.plan_grid;  // blocked = unknown + inflated occupied
    explore::Sdf sdf;
    sdf.build(gm);
    const int rows = gm.rows, cols = gm.cols;
    const double res = gm.resolution;
    std::vector<std::pair<int, int>> blocked, free_cells;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (gm.grid[static_cast<size_t>(r) * cols + c] == 1) blocked.emplace_back(r, c);
            else free_cells.emplace_back(r, c);
        }
    }
    double max_diff = 0.0;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const bool is_blocked = gm.grid[static_cast<size_t>(r) * cols + c] == 1;
            double best = 1e18;
            const auto& ref_set = is_blocked ? free_cells : blocked;
            for (const auto& p : ref_set) {
                const double dr = r - p.first, dc = c - p.second;
                best = std::min(best, dr * dr + dc * dc);
            }
            const double x = (c + 0.5) * res;
            const double y = (r + 0.5) * res;
            double expect = (is_blocked ? -1.0 : 1.0) * std::sqrt(best) * res;
            if (!is_blocked) {
                // E3 R2 fix (default ON): the in-map value is clamped by the
                // distance to the map border, continuous with the out-of-map branch.
                const double W = cols * res, H = rows * res;
                const double db = std::min(std::min(x, W - x), std::min(y, H - y));
                expect = std::min(expect, db);
            }
            max_diff = std::max(max_diff, std::abs(sdf.value(x, y) - expect));
        }
    }
    *n_cells = rows * cols;
    *n_blocked = static_cast<int>(blocked.size());
    return max_diff;
}

// T2 (R2 fix): continuity of the SDF across the map border. Builds a synthetic
// 20 x 10 m map with one blocked block in the middle and scans lines crossing
// all four borders in 0.02 m steps; returns the maximum adjacent jump with the
// border obstacle ON (production default) and, via off_jump, with it OFF.
double sdf_continuity_check(double* off_jump) {
    explore::GridMap gm(20.0, 10.0, 0.2);
    for (int r = 24; r <= 26; ++r) {
        for (int c = 49; c <= 51; ++c) {
            gm.grid[static_cast<size_t>(r) * gm.cols + c] = 1;
        }
    }
    auto max_jump = [&](const explore::Sdf& sdf) {
        const double step = 0.02;
        double best = 0.0;
        auto scan = [&](double x0, double y0, double x1, double y1) {
            const int n = std::max(1, static_cast<int>(std::round(
                                          std::hypot(x1 - x0, y1 - y0) / step)));
            double prev = sdf.value(x0, y0);
            for (int i = 1; i <= n; ++i) {
                const double u = static_cast<double>(i) / n;
                const double v = sdf.value(x0 + (x1 - x0) * u, y0 + (y1 - y0) * u);
                best = std::max(best, std::abs(v - prev));
                prev = v;
            }
        };
        scan(10.0, -0.5, 10.0, 0.5);  // bottom border
        scan(10.0, 9.5, 10.0, 10.5);  // top border
        scan(-0.5, 5.0, 0.5, 5.0);    // left border
        scan(19.5, 5.0, 20.5, 5.0);   // right border
        return best;
    };
    explore::Sdf sdf;  // default: boundary obstacle ON
    sdf.build(gm);
    const double on_jump = max_jump(sdf);
    sdf.set_boundary_obstacle(false);
    *off_jump = max_jump(sdf);
    return on_jump;
}

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> cols;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) cols.push_back(item);
    return cols;
}

// Read the E2 baseline summary CSV: map seed -> row (tag == "e2_seed<seed>").
struct E2Baseline {
    bool ok = false;
    std::map<std::string, std::string> header;
    std::map<int, std::map<std::string, std::string>> rows;
    std::map<int, std::map<std::string, std::string>> rows_nofrontier;
};

E2Baseline read_e2_summary(const std::string& path) {
    E2Baseline b;
    std::ifstream f(path);
    if (!f) return b;
    std::string line;
    if (!std::getline(f, line)) return b;
    const auto hdr = split_csv(line);
    for (size_t i = 0; i < hdr.size(); ++i) b.header[hdr[i]] = std::to_string(i);
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const auto cols = split_csv(line);
        if (cols.size() < hdr.size()) continue;
        std::map<std::string, std::string> row;
        for (size_t i = 0; i < hdr.size(); ++i) row[hdr[i]] = cols[i];
        const std::string& tag = row["tag"];
        int seed = 0;
        try {
            seed = std::stoi(row["seed"]);
        } catch (...) {
            continue;
        }
        if (tag == "e2_seed" + std::to_string(seed)) b.rows[seed] = row;
        else if (tag == "e2_seed" + std::to_string(seed) + "_nofrontier") b.rows_nofrontier[seed] = row;
    }
    b.ok = !b.header.empty();
    return b;
}

}  // namespace

int main(int argc, char** argv) {
    std::string out_dir = "out/e3";
    std::string runs_dir = "out/runs";
    std::string e2_summary = "out/e2/e2_summary.csv";
    std::string seeds_arg = "1,2,3,4,5,6";
    int n_jobs = 0;  // 0 = one thread per job
    for (int i = 1; i + 1 < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--out") out_dir = argv[++i];
        else if (a == "--runs") runs_dir = argv[++i];
        else if (a == "--e2") e2_summary = argv[++i];
        else if (a == "--seeds") seeds_arg = argv[++i];
        else if (a == "--jobs") n_jobs = std::stoi(argv[++i]);
    }
    fs::create_directories(out_dir);
    fs::create_directories(runs_dir);

    std::vector<int> seeds;
    {
        std::stringstream ss(seeds_arg);
        std::string item;
        while (std::getline(ss, item, ',')) seeds.push_back(std::stoi(item));
    }
    const double dens_all[6] = {0.12, 0.14, 0.16, 0.18, 0.12, 0.14};
    auto density_for = [&](int seed) {
        if (seed >= 1 && seed <= 6) return dens_all[seed - 1];
        return 0.12;
    };

    const SensorConfig sensor;  // range 4 m, 360 rays
    ExploreParams P;            // defaults = confirmed E2 params
    P.controller = ControllerType::MincoMpc;
    const MincoMpcParams& M = P.minco_mpc;
    std::cout << "===== E3: rolling closed-loop (MINCO local trajectory + hw2 MPC) =====\n";
    std::cout << "confirmed params: dt_mpc=" << P.dt_mpc << " s, MPC horizon=" << M.mpc.horizon
              << " (u_max=" << M.mpc.u_max << " m/s^2, q_pos=" << M.mpc.q_pos
              << ", q_vel=" << M.mpc.q_vel << ", r_acc=" << M.mpc.r_acc
              << "), T_replan=" << P.t_replan << " s, coverage_threshold="
              << P.coverage_threshold << ", timeout=" << P.timeout << " s, sensor sync=T_replan\n";
    std::cout << "MINCO: L_horizon=" << M.l_horizon << " m, endpoint_clearance="
              << M.endpoint_clearance << " m, end v=a=0, piece_num=" << M.opt.piece_num
              << ", v_ref=" << M.opt.v_ref << ", T_min=" << M.opt.T_min
              << ", max_iterations=" << M.opt.max_iterations << "\n";
    std::cout << "cost: energy=" << M.w_energy << ", time=" << M.w_time
              << ", obstacle=" << M.w_obstacle << ", d_safe=" << M.d_safe
              << ", velocity=" << M.w_velocity << " (v_max=" << M.v_max
              << "), acceleration=" << M.w_acceleration << " (a_max=" << M.a_max
              << "), samples/piece=" << M.samples_per_piece << "\n";
    std::cout << "check: dt=" << M.check_dt << " s, v_tol=" << M.check_v_tol
              << ", a_tol=" << M.check_a_tol << ", obstacle retries=" << M.max_obstacle_retries
              << " (x" << M.obstacle_retry_factor << ")\n";
    std::cout << "R2/failure handling (confirmed 2026-12-29): SDF border obstacle continuous "
                 "(default ON), non-converged accepted iff post-check passes, plan-fail budget "
                 "per frontier=" << M.plan_fail_budget
              << " (permanently unplannable; only-unplannable => plan_failures); "
                 "E2 follower unchanged\n";
    std::cout << "plant: k_drag=" << P.plant.k_drag << ", tau_lag=" << P.plant.tau_lag
              << ", dt_sub=" << P.plant.dt_sub << "\n";

    // ---- T1: SDF equivalence ----
    int sdf_cells = 0, sdf_blocked = 0;
    const double sdf_max_diff = sdf_equivalence_check(&sdf_cells, &sdf_blocked);
    const bool t1_pass = (sdf_max_diff < 1e-9);
    std::cout << "\nT1 SDF equivalence (fast EDT vs brute force): cells=" << sdf_cells
              << ", blocked=" << sdf_blocked << ", max_abs_diff=" << sdf_max_diff << " m => "
              << (t1_pass ? "PASS" : "FAIL") << "\n";
    // ---- T2: SDF border continuity (R2 fix, default ON) ----
    double sdf_off_jump = 0.0;
    const double sdf_on_jump = sdf_continuity_check(&sdf_off_jump);
    const bool t2_pass = (sdf_on_jump <= 0.05);
    std::cout << "T2 SDF border continuity (0.02 m step across all four borders): max_step_on="
              << sdf_on_jump << " m, max_step_off=" << sdf_off_jump << " m => "
              << (t2_pass ? "PASS" : "FAIL") << "\n";

    struct Job {
        std::string tag;
        int seed;
        double density;
        ExploreParams params;
    };
    std::vector<Job> jobs;
    for (int seed : seeds) {
        jobs.push_back({"e3_seed" + std::to_string(seed), seed, density_for(seed), P});
    }
    // Gate-only configuration: coverage threshold disabled (2.0) to observe the
    // natural "no frontier" termination under MINCO + MPC.
    for (int seed : seeds) {
        ExploreParams Pnf = P;
        Pnf.coverage_threshold = 2.0;
        jobs.push_back({"e3_seed" + std::to_string(seed) + "_nofrontier", seed,
                        density_for(seed), Pnf});
    }

    struct JobOut {
        int attempt = 0;
        ExploreRunResult r;
        ReplayResult replay;
        double wall_s = 0.0;
        bool done = false;
    };
    std::vector<JobOut> outs(jobs.size());

    const int n_threads =
        (n_jobs > 0) ? std::min<int>(n_jobs, static_cast<int>(jobs.size()))
                     : static_cast<int>(jobs.size());
    std::atomic<int> next_idx{0};
    const auto wall0 = std::chrono::steady_clock::now();
    std::vector<std::thread> threads;
    for (int th = 0; th < n_threads; ++th) {
        threads.emplace_back([&]() {
            while (true) {
                const int idx = next_idx.fetch_add(1);
                if (idx >= static_cast<int>(jobs.size())) break;
                const Job& job = jobs[static_cast<size_t>(idx)];
                const std::string rdir = runs_dir + "/" + job.tag;
                fs::create_directories(rdir);
                const auto jt0 = std::chrono::steady_clock::now();
                Simulator sim(job.seed, job.density, sensor);
                KnownMap final_map(job.params.width, job.params.height, job.params.resolution,
                                   job.params.inflate_radius);
                ExploreRunResult r =
                    explore::run_exploration(sim, job.params, rdir + "/log.csv", &final_map);
                JobOut& o = outs[static_cast<size_t>(idx)];
                o.attempt = sim.map_info().attempt;
                o.replay = replay_check(rdir + "/log.csv", job.params.dt_mpc, job.params.plant);
                write_config_json(rdir + "/config.json", job.tag, job.seed, job.density, sensor,
                                  job.params);
                write_metrics_json(rdir + "/metrics.json", job.tag, job.seed, job.density, r,
                                   o.replay.bad, o.replay.max_abs_u);
                write_coverage_svg(rdir + "/coverage.svg", job.tag, job.seed, r,
                                   job.params.coverage_threshold);
                write_final_map_svg(rdir + "/final_map.svg", job.tag, r, final_map);
                o.r = std::move(r);
                o.wall_s = std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - jt0)
                               .count();
                o.done = true;
            }
        });
    }
    for (auto& th : threads) th.join();
    const double wall_total =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();

    // ---- report + gates ----
    long g1_planmap_coll = 0, g1_truth_coll = 0, g1_plans = 0;
    double g1_min_truth_clr = std::numeric_limits<double>::infinity();
    long g2_bad = 0;
    long g2_mpc_solves = 0;
    double g2_max_abs_u = 0.0;
    long g3_bad = 0;

    std::ofstream csv(out_dir + "/e3_summary.csv");
    csv << "tag,seed,density,outcome,success,coverage,coverage_aux,t_cov_threshold,end_time,"
           "distance,collisions,min_clearance,replans,periodic,reached_goal,target_lost,"
           "path_conflict,plan_failure,traj_end,replan_ms_mean,replan_ms_max,switches,blacklist,"
           "stuck_events,plan_fail_events,max_speed,known_free,denom_uninflated,replay_bad,"
           "traj_plans,traj_short_skips,minco_opt_calls,minco_opt_failures,nonconverged_accepted,"
           "traj_check_failures,"
           "minco_retries,minco_ms_mean,minco_ms_max,mpc_solves,mpc_ms_mean,mpc_ms_max,traj_vmax,"
           "traj_amax,traj_planmap_coll,traj_truth_coll,traj_min_truth_clr,track_err_rmse,"
           "track_err_max\n";

    for (size_t i = 0; i < jobs.size(); ++i) {
        const Job& job = jobs[i];
        const JobOut& o = outs[i];
        const ExploreRunResult& r = o.r;
        const std::string& tag = job.tag;
        const long replay_bad = o.replay.bad;

        g1_planmap_coll += r.traj_planmap_collision_samples;
        g1_truth_coll += r.traj_truth_collision_samples;
        g1_plans += r.traj_plans;
        if (r.traj_min_truth_clearance >= 0.0) {
            g1_min_truth_clr = std::min(g1_min_truth_clr, r.traj_min_truth_clearance);
        }
        g2_bad += (replay_bad != 0) ? 1 : 0;
        g2_mpc_solves += r.mpc_solves;
        g2_max_abs_u = std::max(g2_max_abs_u, o.replay.max_abs_u);
        const bool valid = r.replans > 0 && r.triggers.total() == r.replans &&
                           r.end_time > 0.0 && r.coverage >= -1e-9 &&
                           r.coverage <= 1.0 + 1e-9 && replay_bad == 0;
        if (tag.find("_nofrontier") == std::string::npos && !valid) ++g3_bad;

        std::cout << "\n[" << tag << "] seed=" << job.seed << " density=" << job.density
                  << " attempt=" << o.attempt << " outcome=" << r.outcome
                  << " success=" << (r.success ? "yes" : "no") << " wall=" << std::fixed
                  << std::setprecision(1) << o.wall_s << " s\n";
        std::cout << "  coverage=" << std::fixed << std::setprecision(4) << r.coverage
                  << " (aux " << r.coverage_aux << ") known_free=" << r.known_free << "/"
                  << r.denom_uninflated << " t_cov_threshold="
                  << (r.coverage_threshold_reached ? r.t_coverage_threshold : -1.0)
                  << " end_time=" << r.end_time << " s distance=" << r.flight_distance << " m\n";
        std::cout << "  collisions=" << r.collisions << " min_clearance=" << r.min_clearance
                  << " m max_speed=" << r.max_speed << " m/s\n";
        std::cout << "  replans=" << r.replans << " (periodic=" << r.triggers.periodic
                  << ", reached_goal=" << r.triggers.reached_goal
                  << ", target_lost=" << r.triggers.target_lost
                  << ", path_conflict=" << r.triggers.path_conflict
                  << ", plan_failure=" << r.triggers.plan_failure
                  << ", traj_end=" << r.triggers.traj_end << ")"
                  << " replan_ms(mean/max)=" << std::setprecision(1) << r.replan_ms_mean << "/"
                  << r.replan_ms_max << "\n";
        std::cout << "  traj_plans=" << r.traj_plans << " short_skips=" << r.traj_short_skips
                  << " minco_calls=" << r.minco_opt_calls
                  << " minco_opt_fail=" << r.minco_opt_failures
                  << " nonconv_acc=" << r.nonconverged_accepted
                  << " check_fail=" << r.traj_check_failures
                  << " (coll=" << r.check_fail_collision
                  << ", v=" << r.check_fail_velocity << ", a=" << r.check_fail_accel
                  << ", max_coll_s=" << r.check_fail_max_coll_samples
                  << ", max_v=" << std::setprecision(3) << r.check_fail_max_v
                  << ", max_a=" << r.check_fail_max_a << ")"
                  << " retries=" << r.minco_retries << " minco_ms(mean/max)="
                  << std::setprecision(1) << r.minco_ms_mean << "/" << r.minco_ms_max
                  << " mpc_ms(mean/max)=" << r.mpc_ms_mean << "/" << r.mpc_ms_max << "\n";
        std::cout << "  traj_vmax=" << std::setprecision(3) << r.traj_vmax
                  << " traj_amax=" << r.traj_amax << " traj_planmap_coll="
                  << r.traj_planmap_collision_samples << " traj_truth_coll="
                  << r.traj_truth_collision_samples << " traj_min_truth_clr="
                  << r.traj_min_truth_clearance << " track_rmse=" << r.track_err_rmse
                  << " track_max=" << r.track_err_max << " replay_bad=" << replay_bad
                  << " max_abs_u=" << o.replay.max_abs_u << "\n";
        std::cout << "  switches=" << r.target_switches << " blacklist=" << r.blacklist_count
                  << " stuck_events=" << r.stuck_blacklist_events
                  << " plan_fail_events=" << r.plan_failure_events << "\n";

        csv << tag << "," << job.seed << "," << job.density << "," << r.outcome << ","
            << (r.success ? 1 : 0) << "," << std::fixed << std::setprecision(6) << r.coverage
            << "," << r.coverage_aux << ","
            << (r.coverage_threshold_reached ? r.t_coverage_threshold : -1.0) << ","
            << r.end_time << "," << r.flight_distance << "," << r.collisions << ","
            << (std::isfinite(r.min_clearance) ? r.min_clearance : -1.0) << "," << r.replans
            << "," << r.triggers.periodic << "," << r.triggers.reached_goal << ","
            << r.triggers.target_lost << "," << r.triggers.path_conflict << ","
            << r.triggers.plan_failure << "," << r.triggers.traj_end << ","
            << std::setprecision(2) << r.replan_ms_mean << "," << r.replan_ms_max << ","
            << r.target_switches << "," << r.blacklist_count << ","
            << r.stuck_blacklist_events << "," << r.plan_failure_events << ","
            << std::setprecision(6) << r.max_speed << "," << r.known_free << ","
            << r.denom_uninflated << "," << replay_bad << "," << r.traj_plans << ","
            << r.traj_short_skips << "," << r.minco_opt_calls << "," << r.minco_opt_failures
            << "," << r.nonconverged_accepted << "," << r.traj_check_failures << ","
            << r.minco_retries << ","
            << std::setprecision(2) << r.minco_ms_mean << "," << r.minco_ms_max << ","
            << r.mpc_solves << "," << r.mpc_ms_mean << "," << r.mpc_ms_max << ","
            << std::setprecision(4) << r.traj_vmax << "," << r.traj_amax << ","
            << r.traj_planmap_collision_samples << "," << r.traj_truth_collision_samples << ","
            << r.traj_min_truth_clearance << "," << std::setprecision(6) << r.track_err_rmse
            << "," << r.track_err_max << "\n";
    }

    // ---- G3: E2 vs E3 comparison on the standard seeds ----
    const E2Baseline e2 = read_e2_summary(e2_summary);
    std::ofstream cmp(out_dir + "/e3_compare_E2.csv");
    cmp << "seed,density,"
           "E2_outcome,E3_outcome,E2_success,E3_success,"
           "E2_coverage,E3_coverage,E2_t_cov_threshold,E3_t_cov_threshold,"
           "E2_end_time,E3_end_time,E2_distance,E3_distance,"
           "E2_collisions,E3_collisions,E2_min_clearance,E3_min_clearance,"
           "E2_replans,E3_replans,E2_replan_ms_mean,E3_replan_ms_mean,"
           "E2_replan_ms_max,E3_replan_ms_max,E2_max_speed,E3_max_speed,"
           "E2_switches,E3_switches,E2_blacklist,E3_blacklist,"
           "E3_traj_plans,E3_traj_end,E3_minco_ms_mean,E3_mpc_ms_mean,"
           "E3_track_err_rmse,E3_traj_min_truth_clr\n";
    int cmp_rows = 0;
    int missing_e2 = 0;
    for (size_t i = 0; i < jobs.size(); ++i) {
        const Job& job = jobs[i];
        if (job.tag.find("_nofrontier") != std::string::npos) continue;
        const ExploreRunResult& r = outs[i].r;
        auto it = e2.rows.find(job.seed);
        if (it == e2.rows.end()) {
            ++missing_e2;
            cmp << job.seed << "," << job.density << ",,,,,,,,,,,,,,,,,,,,,,,,,,,,,,"
                << r.traj_plans << "," << r.triggers.traj_end << "," << r.minco_ms_mean << ","
                << r.mpc_ms_mean << "," << r.track_err_rmse << "," << r.traj_min_truth_clearance
                << "\n";
            ++cmp_rows;
            continue;
        }
        const auto& b = it->second;
        const double e2_cov = std::stod(b.at("coverage"));
        const double e2_tcov = std::stod(b.at("t_cov_threshold"));
        const double e3_tcov = r.coverage_threshold_reached ? r.t_coverage_threshold : -1.0;
        cmp << job.seed << "," << job.density << "," << b.at("outcome") << "," << r.outcome << ","
            << b.at("success") << "," << (r.success ? 1 : 0) << "," << e2_cov << ","
            << std::setprecision(6) << r.coverage << "," << e2_tcov << "," << e3_tcov << ","
            << b.at("end_time") << "," << r.end_time << "," << b.at("distance") << ","
            << r.flight_distance << "," << b.at("collisions") << "," << r.collisions << ","
            << b.at("min_clearance") << ","
            << (std::isfinite(r.min_clearance) ? r.min_clearance : -1.0) << ","
            << b.at("replans") << "," << r.replans << "," << b.at("replan_ms_mean") << ","
            << std::setprecision(2) << r.replan_ms_mean << "," << b.at("replan_ms_max") << ","
            << r.replan_ms_max << "," << b.at("max_speed") << "," << std::setprecision(6)
            << r.max_speed << "," << b.at("switches") << "," << r.target_switches << ","
            << b.at("blacklist") << "," << r.blacklist_count << "," << r.traj_plans << ","
            << r.triggers.traj_end << "," << std::setprecision(2) << r.minco_ms_mean << ","
            << r.mpc_ms_mean << "," << std::setprecision(6) << r.track_err_rmse << ","
            << r.traj_min_truth_clearance << "\n";
        ++cmp_rows;
    }

    const bool g1_pass = (g1_plans > 0 && g1_planmap_coll == 0 && g1_truth_coll == 0);
    const bool g2_pass = (g2_bad == 0 && g2_mpc_solves > 0 && g2_max_abs_u <= 5.0 + 1e-9);
    const bool g3_pass = (e2.ok && missing_e2 == 0 && g3_bad == 0 &&
                          cmp_rows == static_cast<int>(seeds.size()));

    std::cout << "\n----- E3 results (parallel jobs=" << n_threads << ", wall=" << std::fixed
              << std::setprecision(1) << wall_total << " s) -----\n";
    std::cout << "G1 local trajectories collision-free (plan map + truth map): traj_plans="
              << g1_plans << " planmap_coll_samples=" << g1_planmap_coll
              << " truth_coll_samples=" << g1_truth_coll << " min_traj_truth_clearance="
              << (std::isfinite(g1_min_truth_clr) ? g1_min_truth_clr : -1.0) << " m => "
              << (g1_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G2 MPC state driven by Plant: runs_with_replay_bad=" << g2_bad
              << " mpc_solves=" << g2_mpc_solves << " max_abs_u=" << std::setprecision(4)
              << g2_max_abs_u << " (u_max=" << M.mpc.u_max << ") => "
              << (g2_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G3 E2 vs E3 comparison: rows=" << cmp_rows << " missing_E2_baseline="
              << missing_e2 << " invalid_standard_runs=" << g3_bad
              << " (E2 baseline: " << e2_summary << (e2.ok ? "" : " NOT FOUND") << ") => "
              << (g3_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "T1 SDF equivalence: max_abs_diff=" << sdf_max_diff << " m => "
              << (t1_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "T2 SDF border continuity: max_step_on=" << sdf_on_jump
              << " m, max_step_off=" << sdf_off_jump << " m => "
              << (t2_pass ? "PASS" : "FAIL") << "\n";
    const int npass = (g1_pass ? 1 : 0) + (g2_pass ? 1 : 0) + (g3_pass ? 1 : 0);
    std::cout << "\nE3 summary: " << npass << "/3 gates PASS (T1 "
              << (t1_pass ? "PASS" : "FAIL") << ", T2 " << (t2_pass ? "PASS" : "FAIL") << ")\n";

    std::ofstream gates(out_dir + "/e3_gates.csv");
    gates << "gate,name,pass,detail\n";
    gates << "G1,local_traj_collision_free_plan_and_truth," << (g1_pass ? 1 : 0)
          << ",\"traj_plans=" << g1_plans << ";planmap_coll_samples=" << g1_planmap_coll
          << ";truth_coll_samples=" << g1_truth_coll << ";min_traj_truth_clearance="
          << (std::isfinite(g1_min_truth_clr) ? g1_min_truth_clr : -1.0) << "\"\n";
    gates << "G2,mpc_plant_replay_and_u_box," << (g2_pass ? 1 : 0) << ",\"replay_bad_runs="
          << g2_bad << ";mpc_solves=" << g2_mpc_solves << ";max_abs_u=" << g2_max_abs_u
          << "\"\n";
    gates << "G3,e2_vs_e3_same_seeds," << (g3_pass ? 1 : 0) << ",\"rows=" << cmp_rows
          << ";missing_e2=" << missing_e2 << ";invalid_standard_runs=" << g3_bad << "\"\n";
    gates << "T1,sdf_fast_edt_equivalence," << (t1_pass ? 1 : 0) << ",\"max_abs_diff="
          << sdf_max_diff << "\"\n";
    gates << "T2,sdf_border_continuity," << (t2_pass ? 1 : 0) << ",\"max_step_on="
          << sdf_on_jump << ";max_step_off=" << sdf_off_jump << ";step=0.02\"\n";

    return (g1_pass && g2_pass && g3_pass && t1_pass && t2_pass) ? 0 : 1;
}
