// E4 batch experiments: run ONE closed-loop MINCO+MPC exploration with a
// configuration read from the command line and archive it in the same format
// as e3_check (docs/task_spec.md sections 6 and 9, E4; parameters confirmed
// 2026-12-29):
//   out/runs/<tag>/{config.json, log.csv, metrics.json, coverage.svg,
//                   final_map.svg}
// The experiment matrix (main / lambda=0 / v_max sweep / repeat) is driven by
// tools/e4_run.py, which invokes this binary once per run.
//
// Everything except the swept parameters equals the confirmed E3 defaults
// (see docs/params.md): controller MincoMpc, R_sense 4 m / 360 rays,
// lambda 0.5, v_max 2 m/s, coverage_threshold 0.95, timeout 300 s.
//
// The JSON/SVG writers and the Plant replay check below are copied from
// e3_check.cpp so that config.json / metrics.json / log.csv stay field-for-field
// compatible with the archived E3 runs (config.json differs only in "tag").
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "explore_core/explore_loop.hpp"
#include "explore_core/known_map.hpp"
#include "explore_core/plant.hpp"
#include "explore_core/simulator.hpp"

namespace fs = std::filesystem;
using explore::ControllerType;
using explore::ExploreParams;
using explore::ExploreRunResult;
using explore::GoalSelectorParams;
using explore::KnownMap;
using explore::MincoMpcParams;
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

// Same format as e3_check.cpp:write_config_json (E3 runs' config.json).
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

// Same format as e3_check.cpp:write_metrics_json (E3 runs' metrics.json).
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

// Coverage-vs-time SVG (vector), same layout as e3_check.cpp.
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

// Final-map + trajectory SVG (vector; cells drawn as rects), same layout as e3_check.cpp.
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
        f << "<line x1=\"" << ML - 4 << "\" y1=\"" << Y(y) << "\" x2=\"" << ML << "\" y2=\""
          << Y(y) << "\" stroke=\"#000000\"/>\n";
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
// logged actual states (same check as E2/E3).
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

double density_for(int seed) {
    static const double dens[6] = {0.12, 0.14, 0.16, 0.18, 0.12, 0.14};
    if (seed >= 1 && seed <= 6) return dens[seed - 1];
    return 0.12;
}

void usage(const char* argv0) {
    std::cerr << "usage: " << argv0
              << " --tag <tag> --seed <1..6> [--density <d>] [--lambda <0.5>]"
                 " [--v-max <2.0>] [--r-sense <4.0>] [--num-rays <360>]"
                 " [--coverage-threshold <0.95>] [--timeout <300>] [--runs <out/runs>]\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string tag;
    int seed = 0;
    double density = -1.0;  // <0 -> from seed
    double lambda = 0.5;
    double v_max = 2.0;
    double r_sense = 4.0;
    int num_rays = 360;
    double coverage_threshold = 0.95;
    double timeout = 300.0;
    std::string runs_dir = "out/runs";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--tag") tag = need("--tag");
        else if (a == "--seed") seed = std::stoi(need("--seed"));
        else if (a == "--density") density = std::stod(need("--density"));
        else if (a == "--lambda") lambda = std::stod(need("--lambda"));
        else if (a == "--v-max") v_max = std::stod(need("--v-max"));
        else if (a == "--r-sense") r_sense = std::stod(need("--r-sense"));
        else if (a == "--num-rays") num_rays = std::stoi(need("--num-rays"));
        else if (a == "--coverage-threshold") coverage_threshold = std::stod(need("--coverage-threshold"));
        else if (a == "--timeout") timeout = std::stod(need("--timeout"));
        else if (a == "--runs") runs_dir = need("--runs");
        else {
            usage(argv[0]);
            return 2;
        }
    }
    if (tag.empty() || seed <= 0) {
        usage(argv[0]);
        return 2;
    }
    if (density < 0.0) density = density_for(seed);

    SensorConfig sensor;
    sensor.range = r_sense;
    sensor.num_rays = num_rays;
    ExploreParams P;  // defaults = confirmed E3 params
    P.controller = ControllerType::MincoMpc;
    P.selector.lambda = lambda;
    P.minco_mpc.v_max = v_max;
    P.coverage_threshold = coverage_threshold;
    P.timeout = timeout;

    const std::string rdir = runs_dir + "/" + tag;
    fs::create_directories(rdir);

    const auto t0 = std::chrono::steady_clock::now();
    Simulator sim(seed, density, sensor);
    KnownMap final_map(P.width, P.height, P.resolution, P.inflate_radius);
    ExploreRunResult r = explore::run_exploration(sim, P, rdir + "/log.csv", &final_map);
    const ReplayResult replay = replay_check(rdir + "/log.csv", P.dt_mpc, P.plant);
    const double wall_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    bool ok = true;
    ok &= write_config_json(rdir + "/config.json", tag, seed, density, sensor, P);
    ok &= write_metrics_json(rdir + "/metrics.json", tag, seed, density, r, replay.bad,
                             replay.max_abs_u);
    ok &= write_coverage_svg(rdir + "/coverage.svg", tag, seed, r, P.coverage_threshold);
    ok &= write_final_map_svg(rdir + "/final_map.svg", tag, r, final_map);
    if (!ok) {
        std::cerr << "[" << tag << "] failed to write output files in " << rdir << "\n";
        return 1;
    }

    const bool valid = r.replans > 0 && r.triggers.total() == r.replans && r.end_time > 0.0 &&
                       r.coverage >= -1e-9 && r.coverage <= 1.0 + 1e-9 && replay.bad == 0;
    std::cout << "[" << tag << "] seed=" << seed << " density=" << density
              << " lambda=" << lambda << " v_max=" << v_max << " r_sense=" << r_sense
              << " num_rays=" << num_rays << " attempt=" << sim.map_info().attempt
              << " outcome=" << r.outcome << " success=" << (r.success ? "yes" : "no")
              << " wall=" << std::fixed << std::setprecision(1) << wall_s << " s\n";
    std::cout << "  coverage=" << std::fixed << std::setprecision(4) << r.coverage
              << " t_cov_threshold="
              << (r.coverage_threshold_reached ? r.t_coverage_threshold : -1.0)
              << " end_time=" << r.end_time << " s distance=" << r.flight_distance
              << " m collisions=" << r.collisions << " min_clearance=" << r.min_clearance
              << " m max_speed=" << r.max_speed << " m/s\n";
    std::cout << "  replans=" << r.replans << " switches=" << r.target_switches
              << " blacklist=" << r.blacklist_count << " stuck_events="
              << r.stuck_blacklist_events << " plan_fail_events=" << r.plan_failure_events
              << " traj_plans=" << r.traj_plans
              << " minco_opt_fail=" << r.minco_opt_failures
              << " nonconv_acc=" << r.nonconverged_accepted
              << " check_fail=" << r.traj_check_failures << " replay_bad=" << replay.bad
              << " max_abs_u=" << std::setprecision(4) << replay.max_abs_u
              << " valid=" << (valid ? "yes" : "no") << "\n";
    return 0;
}
