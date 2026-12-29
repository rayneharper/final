// E2 verification: rolling closed-loop exploration with a simple path follower
// (actual state integrated by the hw2 Plant; truth only inside Simulator).
// Gates (docs/task_spec.md section 9, E2):
//   G1  at least one map terminates with "no frontier" (outcome no_frontier)
//   G2  truth collisions = 0 across all runs
//   G3  complete rolling records: replans > 0, trigger counts sum to replans,
//       coverage/time/distance present; and the logged actual states replay
//       exactly under Plant::step(u, dt) -> state is produced by the controlled
//       model integration (not an ideal trajectory playback)
// Outputs: out/runs/<tag>/{config.json, log.csv, metrics.json, coverage.svg,
//          final_map.svg}; out/e2/e2_summary.csv; out/logs/e2_check.log.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "explore_core/explore_loop.hpp"
#include "explore_core/known_map.hpp"
#include "explore_core/plant.hpp"
#include "explore_core/simulator.hpp"

namespace fs = std::filesystem;
using explore::CellState;
using explore::ExploreParams;
using explore::ExploreRunResult;
using explore::GoalSelectorParams;
using explore::KnownMap;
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
    f << "{\n";
    f << "  \"tag\": \"" << tag << "\",\n";
    f << "  \"seed\": " << seed << ",\n";
    f << "  \"density\": " << density << ",\n";
    f << "  \"world\": {\"width\": " << P.width << ", \"height\": " << P.height
      << ", \"resolution\": " << P.resolution << ", \"inflate_radius\": " << P.inflate_radius
      << ", \"start\": [" << P.start_x << ", " << P.start_y << "]},\n";
    f << "  \"sensor\": {\"range\": " << sensor.range << ", \"num_rays\": " << sensor.num_rays
      << ", \"noise\": 0, \"sync\": \"t_replan\"},\n";
    f << "  \"timing\": {\"dt_mpc\": " << P.dt_mpc << ", \"t_replan\": " << P.t_replan
      << ", \"min_replan_gap\": " << P.min_replan_gap << "},\n";
    f << "  \"termination\": {\"coverage_threshold\": " << P.coverage_threshold
      << ", \"timeout\": " << P.timeout << "},\n";
    f << "  \"follower\": {\"v_max\": " << P.v_max << ", \"u_max\": " << P.u_max
      << ", \"k_v\": " << P.k_v << ", \"k_ct\": " << P.k_ct << ", \"a_dec\": " << P.a_dec
      << ", \"stop_margin\": " << P.stop_margin << ", \"reach_tol\": " << P.reach_tol
      << ", \"k_clear\": " << P.k_clear << ", \"clearance_range\": " << P.clearance_range
      << "},\n";
    f << "  \"failure_handling\": {\"max_consecutive_stuck\": " << P.max_consecutive_stuck
      << ", \"max_consecutive_plan_fail\": " << P.max_consecutive_plan_fail << "},\n";
    f << "  \"selector\": {\"lambda\": " << S.lambda << ", \"hysteresis\": " << S.hysteresis
      << ", \"t_stuck\": " << S.t_stuck << ", \"blacklist_duration\": " << S.blacklist_duration
      << ", \"min_frontier_size\": " << S.min_frontier_size
      << ", \"progress_eps\": " << S.progress_eps << "},\n";
    f << "  \"plant\": {\"k_drag\": " << P.plant.k_drag << ", \"tau_lag\": " << P.plant.tau_lag
      << ", \"dt_sub\": " << P.plant.dt_sub << "}\n";
    f << "}\n";
    return true;
}

bool write_metrics_json(const std::string& path, const std::string& tag, int seed, double density,
                        const ExploreRunResult& r) {
    std::ofstream f(path);
    if (!f) return false;
    f << "{\n";
    f << "  \"tag\": \"" << tag << "\",\n";
    f << "  \"seed\": " << seed << ",\n";
    f << "  \"density\": " << density << ",\n";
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
      << ", \"plan_failure\": " << r.triggers.plan_failure << "},\n";
    f << "  \"replan_ms_mean\": " << json_num(r.replan_ms_mean) << ",\n";
    f << "  \"replan_ms_max\": " << json_num(r.replan_ms_max) << ",\n";
    f << "  \"target_switches\": " << r.target_switches << ",\n";
    f << "  \"blacklist_count\": " << r.blacklist_count << ",\n";
    f << "  \"stuck_blacklist_events\": " << r.stuck_blacklist_events << ",\n";
    f << "  \"plan_failure_events\": " << r.plan_failure_events << ",\n";
    f << "  \"max_speed\": " << json_num(r.max_speed) << "\n";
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
    // nice x tick step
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
    // axes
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
    // threshold line
    f << "<line x1=\"" << ML << "\" y1=\"" << Y(threshold) << "\" x2=\"" << ML + pw << "\" y2=\""
      << Y(threshold) << "\" stroke=\"#d62728\" stroke-width=\"1\" stroke-dasharray=\"5,4\"/>\n";
    f << "<text x=\"" << ML + pw - 4 << "\" y=\"" << Y(threshold) - 4
      << "\" font-size=\"10\" text-anchor=\"end\" fill=\"#d62728\">threshold " << threshold
      << "</text>\n";
    // coverage curve (downsampled to <= 1500 points)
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
            const CellState s = km.state(row, c);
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
    // actual trajectory (downsampled to <= 4000 points)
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

// Replay the logged applied controls u through Plant and compare with the
// logged actual states. Returns the number of mismatching rows.
long replay_check(const std::string& log_path, double dt_mpc, const PlantParams& pp) {
    std::ifstream f(log_path);
    if (!f) return -1;
    struct Row {
        double t, px, py, vx, vy, ux, uy;
    };
    std::vector<Row> rows;
    std::string line;
    std::getline(f, line);  // header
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
    if (rows.empty()) return -1;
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
        if (i + 1 < rows.size()) {
            // Rows are spaced exactly dt_mpc apart in simulation time; use the
            // exact dt_mpc value (recomputing from printed t flips Plant's
            // substep count 50<->51 due to decimal rounding).
            plant.step(Eigen::Vector2d(rows[i].ux, rows[i].uy), dt_mpc);
        }
    }
    return bad;
}

}  // namespace

int main(int argc, char** argv) {
    std::string out_dir = "out/e2";
    std::string runs_dir = "out/runs";
    std::string seeds_arg = "1,2,3,4,5,6";
    for (int i = 1; i + 1 < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--out") out_dir = argv[++i];
        else if (a == "--runs") runs_dir = argv[++i];
        else if (a == "--seeds") seeds_arg = argv[++i];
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
    std::cout << "===== E2: rolling closed-loop (simple path follower) =====\n";
    std::cout << "confirmed params: T_replan=" << P.t_replan
              << " s, coverage_threshold=" << P.coverage_threshold
              << ", timeout=" << P.timeout << " s, sensor sync=T_replan\n";
    std::cout << "follower: v_max=" << P.v_max << " m/s, u_max=" << P.u_max
              << " m/s^2, k_v=" << P.k_v << ", k_ct=" << P.k_ct << ", a_dec=" << P.a_dec
              << ", stop_margin=" << P.stop_margin << " m, reach_tol=" << P.reach_tol
              << " m, k_clear=" << P.k_clear << "\n";
    std::cout << "plant: k_drag=" << P.plant.k_drag << ", tau_lag=" << P.plant.tau_lag
              << ", dt_sub=" << P.plant.dt_sub << ", dt_mpc=" << P.dt_mpc << "\n";

    long g1_no_frontier_runs = 0;
    long g2_collisions = 0;
    long g3_bad = 0;
    double min_clearance_all = std::numeric_limits<double>::infinity();

    std::ofstream csv(out_dir + "/e2_summary.csv");
    csv << "tag,seed,density,outcome,success,coverage,coverage_aux,t_cov_threshold,end_time,"
           "distance,collisions,min_clearance,replans,periodic,reached_goal,target_lost,"
           "path_conflict,plan_failure,replan_ms_mean,replan_ms_max,switches,blacklist,"
           "stuck_events,plan_fail_events,max_speed,known_free,denom_uninflated,replay_bad\n";

    struct Job {
        std::string tag;
        int seed;
        double density;
        ExploreParams params;
    };
    std::vector<Job> jobs;
    for (int seed : seeds) {
        jobs.push_back({"e2_seed" + std::to_string(seed), seed, density_for(seed), P});
    }
    // Gate-only configuration: coverage threshold disabled (set to 2.0) so the
    // run continues until the natural "no frontier" termination can be observed.
    // Reported separately with tag suffix "_nofrontier".
    for (int seed : seeds) {
        ExploreParams Pnf = P;
        Pnf.coverage_threshold = 2.0;
        jobs.push_back({"e2_seed" + std::to_string(seed) + "_nofrontier", seed,
                        density_for(seed), Pnf});
    }

    for (const Job& job : jobs) {
        const int seed = job.seed;
        const double density = job.density;
        const std::string& tag = job.tag;
        const ExploreParams& Pj = job.params;
        const std::string rdir = runs_dir + "/" + tag;
        fs::create_directories(rdir);

        Simulator sim(seed, density, sensor);
        KnownMap final_map(Pj.width, Pj.height, Pj.resolution, Pj.inflate_radius);
        const ExploreRunResult r =
            explore::run_exploration(sim, Pj, rdir + "/log.csv", &final_map);

        write_config_json(rdir + "/config.json", tag, seed, density, sensor, Pj);
        write_metrics_json(rdir + "/metrics.json", tag, seed, density, r);
        write_coverage_svg(rdir + "/coverage.svg", tag, seed, r, Pj.coverage_threshold);
        write_final_map_svg(rdir + "/final_map.svg", tag, r, final_map);
        const long replay_bad = replay_check(rdir + "/log.csv", Pj.dt_mpc, Pj.plant);

        // ---- gates ----
        if (r.outcome == "no_frontier") ++g1_no_frontier_runs;
        g2_collisions += r.collisions;
        if (std::isfinite(r.min_clearance)) {
            min_clearance_all = std::min(min_clearance_all, r.min_clearance);
        }
        if (r.replans <= 0 || r.triggers.total() != r.replans || r.end_time <= 0.0 ||
            r.flight_distance <= 0.0 || r.coverage < -1e-9 || r.coverage > 1.0 + 1e-9 ||
            replay_bad != 0) {
            ++g3_bad;
        }

        std::cout << "\n[" << tag << "] seed=" << seed << " density=" << density
                  << " attempt=" << sim.map_info().attempt << " outcome=" << r.outcome
                  << " success=" << (r.success ? "yes" : "no") << "\n";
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
                  << ", plan_failure=" << r.triggers.plan_failure << ")"
                  << " replan_ms(mean/max)=" << std::setprecision(3) << r.replan_ms_mean << "/"
                  << r.replan_ms_max << " switches=" << r.target_switches
                  << " blacklist=" << r.blacklist_count
                  << " stuck_events=" << r.stuck_blacklist_events
                  << " plan_fail_events=" << r.plan_failure_events
                  << " replay_bad=" << replay_bad << "\n";

        csv << tag << "," << seed << "," << density << "," << r.outcome << ","
            << (r.success ? 1 : 0) << "," << std::fixed << std::setprecision(6) << r.coverage
            << "," << r.coverage_aux << ","
            << (r.coverage_threshold_reached ? r.t_coverage_threshold : -1.0) << ","
            << r.end_time << "," << r.flight_distance << "," << r.collisions << ","
            << (std::isfinite(r.min_clearance) ? r.min_clearance : -1.0) << "," << r.replans
            << "," << r.triggers.periodic << "," << r.triggers.reached_goal << ","
            << r.triggers.target_lost << "," << r.triggers.path_conflict << ","
            << r.triggers.plan_failure << "," << std::setprecision(4) << r.replan_ms_mean << ","
            << r.replan_ms_max << "," << r.target_switches << "," << r.blacklist_count << ","
            << r.stuck_blacklist_events << "," << r.plan_failure_events << "," << r.max_speed
            << "," << r.known_free << "," << r.denom_uninflated << "," << replay_bad << "\n";
    }

    const bool g1_pass = (g1_no_frontier_runs > 0);
    const bool g2_pass = (g2_collisions == 0);
    const bool g3_pass = (g3_bad == 0);

    std::cout << "\n----- E2 results -----\n";
    std::cout << "G1 no-frontier termination : runs_with_no_frontier=" << g1_no_frontier_runs
              << "/" << jobs.size() << " runs => " << (g1_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G2 truth collisions        : total=" << g2_collisions
              << " min_clearance=" << min_clearance_all << " m => "
              << (g2_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G3 rolling records + plant replay : violations=" << g3_bad << " => "
              << (g3_pass ? "PASS" : "FAIL") << "\n";
    const int ngates = 3;
    const int npass = (g1_pass ? 1 : 0) + (g2_pass ? 1 : 0) + (g3_pass ? 1 : 0);
    std::cout << "\nE2 summary: " << npass << "/" << ngates << " gates PASS\n";

    std::ofstream gates(out_dir + "/e2_gates.csv");
    gates << "gate,name,pass,detail\n";
    gates << "G1,no_frontier_termination," << (g1_pass ? 1 : 0) << ",\"runs_no_frontier="
          << g1_no_frontier_runs << ";runs=" << jobs.size() << "\"\n";
    gates << "G2,truth_collisions_zero," << (g2_pass ? 1 : 0) << ",\"total_collisions="
          << g2_collisions << ";min_clearance=" << min_clearance_all << "\"\n";
    gates << "G3,rolling_records_and_plant_replay," << (g3_pass ? 1 : 0)
          << ",\"violations=" << g3_bad << "\"\n";

    return (g1_pass && g2_pass && g3_pass) ? 0 : 1;
}
