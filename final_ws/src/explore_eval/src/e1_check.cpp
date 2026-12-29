// E1 verification: frontier detection, clustering, target selection.
// Gates (docs/task_spec.md section 9, E1):
//   G1  frontier detection/clustering matches an independent reference
//       implementation (cells, sizes, filtering, stats) on partial real maps
//   G2  representative points: in cluster, closest to centroid, passable,
//       A*-reachable on the planning map (same connectivity as astar)
//   G3  target selection: lambda=0 picks the nearest cluster (min L),
//       lambda=0.5 picks min J; information gain matches brute-force count
//   G4  unreachable frontiers are filtered (synthetic: enclosed pocket, wall-
//       separated region, mixed reachable+unreachable map)
// Extra checks (EXPLAN rows):
//   T1  min_frontier_size filter (3-cell corner cluster kept at 3, dropped at 4)
//   T2  hysteresis rule respected while the robot moves between two clusters
//   T3  stuck detection (T_stuck=10 s) -> temporary blacklist (30 s) lifecycle
//   T4  report_plan_failure -> blacklist -> reselect
// Figures: SVG snapshots of fixed partially-known maps (out/e1/*.svg).
//
// Confirmed E1 parameters (2026-12-28): J_k = L~_k - lambda * G~_k with
// per-decision max normalization (lambda=0.5), min_frontier_size=3,
// hysteresis=20%, T_stuck=10 s, temporary blacklist 30 s.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "explore_core/astar.hpp"
#include "explore_core/frontier.hpp"
#include "explore_core/goal_selector.hpp"
#include "explore_core/grid_map.hpp"
#include "explore_core/known_map.hpp"
#include "explore_core/simulator.hpp"

namespace fs = std::filesystem;
using explore::CellState;
using explore::FrontierCluster;
using explore::FrontierStats;
using explore::FREE;
using explore::GoalCandidate;
using explore::GoalSelector;
using explore::GoalSelectorParams;
using explore::KnownMap;
using explore::OCCUPIED;
using explore::SelectionResult;
using explore::SensorConfig;
using explore::Simulator;
using explore::UNKNOWN;

namespace {

constexpr double kW = 20.0;
constexpr double kH = 10.0;
constexpr double kRes = 0.2;
constexpr double kInflate = 0.4;
constexpr double kSX = 1.5;
constexpr double kSY = 1.5;

const char* kPalette[] = {"#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4",
                          "#46a0a0", "#f032e6", "#808000", "#000075", "#9a6324"};
constexpr int kPaletteSize = 10;

// ---------------------------------------------------------------------------
// Independent reference clustering (deliberately does NOT call frontier.cpp
// helpers; only KnownMap public API) used as the G1 oracle.
// ---------------------------------------------------------------------------
struct RefClusters {
    std::vector<std::vector<std::pair<int, int>>> clusters;
    int total = 0;
    int unreachable = 0;
    int before = 0;
    int dropped = 0;
};

RefClusters ref_clusters(const KnownMap& map, std::pair<int, int> robot_rc, int min_size) {
    const int rows = map.rows();
    const int cols = map.cols();
    const int dr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    const int dc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    auto is_frontier = [&](int r, int c) -> bool {
        if (map.state(r, c) != FREE) return false;
        for (int k = 0; k < 8; ++k) {
            const int nr = r + dr[k], nc = c + dc[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            if (map.state(nr, nc) == UNKNOWN) return true;
        }
        return false;
    };
    std::vector<std::vector<uint8_t>> reach(rows, std::vector<uint8_t>(cols, 0));
    if (map.passable(robot_rc.first, robot_rc.second)) {
        std::queue<std::pair<int, int>> q;
        reach[robot_rc.first][robot_rc.second] = 1;
        q.push(robot_rc);
        while (!q.empty()) {
            const auto cur = q.front();
            q.pop();
            for (int k = 0; k < 8; ++k) {
                const int nr = cur.first + dr[k], nc = cur.second + dc[k];
                if (!map.passable(nr, nc)) continue;
                if (dr[k] != 0 && dc[k] != 0) {
                    if (!map.passable(cur.first + dr[k], cur.second) ||
                        !map.passable(cur.first, cur.second + dc[k])) {
                        continue;
                    }
                }
                if (reach[nr][nc]) continue;
                reach[nr][nc] = 1;
                q.push({nr, nc});
            }
        }
    }
    RefClusters out;
    std::vector<std::vector<uint8_t>> visited(rows, std::vector<uint8_t>(cols, 0));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (!is_frontier(r, c)) continue;
            ++out.total;
            if (!reach[r][c]) ++out.unreachable;
        }
    }
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (!is_frontier(r, c) || !reach[r][c] || visited[r][c]) continue;
            ++out.before;
            std::vector<std::pair<int, int>> comp;
            std::queue<std::pair<int, int>> q;
            visited[r][c] = 1;
            q.push({r, c});
            while (!q.empty()) {
                const auto cur = q.front();
                q.pop();
                comp.push_back(cur);
                for (int k = 0; k < 8; ++k) {
                    const int nr = cur.first + dr[k], nc = cur.second + dc[k];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    if (!is_frontier(nr, nc) || !reach[nr][nc] || visited[nr][nc]) continue;
                    visited[nr][nc] = 1;
                    q.push({nr, nc});
                }
            }
            std::sort(comp.begin(), comp.end());
            if (static_cast<int>(comp.size()) < min_size) {
                ++out.dropped;
                continue;
            }
            out.clusters.push_back(comp);
        }
    }
    return out;
}

long brute_force_gain(const KnownMap& map, double x, double y, double range_m) {
    long n = 0;
    const double res = map.resolution();
    for (int r = 0; r < map.rows(); ++r) {
        for (int c = 0; c < map.cols(); ++c) {
            if (map.state(r, c) != UNKNOWN) continue;
            const double dx = (c + 0.5) * res - x;
            const double dy = (r + 0.5) * res - y;
            if (dx * dx + dy * dy <= range_m * range_m + 1e-9) ++n;
        }
    }
    return n;
}

// ---------------------------------------------------------------------------
// SVG snapshot writer (vector; cells drawn as rects, no raster images).
// ---------------------------------------------------------------------------
struct SvgInput {
    int seed = 0;
    int step = 0;
    double robot_x = 0.0, robot_y = 0.0;
    double sensor_range = 4.0;
    const KnownMap* map = nullptr;
    const std::vector<FrontierCluster>* clusters = nullptr;
    const FrontierStats* stats = nullptr;
    const std::vector<uint8_t>* raw_mask = nullptr;
    const std::vector<uint8_t>* reach = nullptr;
    const SelectionResult* sel_l05 = nullptr;
    const SelectionResult* sel_l0 = nullptr;
    const std::vector<std::pair<int, int>>* path_l05 = nullptr;
    const std::vector<std::pair<int, int>>* path_l0 = nullptr;
};

const char* state_color(CellState s) {
    if (s == UNKNOWN) return "#e3e3e3";
    if (s == FREE) return "#ffffff";
    return "#262626";
}

std::string target_text(const SelectionResult* r) {
    if (!r || !r->has_target) return "none";
    const GoalCandidate& t = r->target;
    std::ostringstream os;
    os << std::fixed << std::setprecision(3) << "#" << t.cluster.id << " (L=" << t.L
       << ", G=" << t.G << ", J=" << t.J << ")";
    return os.str();
}

bool write_svg(const std::string& path, const SvgInput& in) {
    const KnownMap& km = *in.map;
    const double W = km.width();
    const double H = km.height();
    const double res = km.resolution();
    const int rows = km.rows();
    const int cols = km.cols();
    const double S = 50.0;  // px per meter
    const double ML = 60.0, MT = 64.0, MR = 20.0, MB = 60.0;
    const double mapW = W * S;
    const double mapH = H * S;
    const double legendH = 54.0;
    const double totalW = ML + mapW + MR;
    const double totalH = MT + mapH + MB + legendH;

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

    // --- title ---
    f << "<text x=\"" << ML << "\" y=\"15\" font-size=\"13\" font-weight=\"bold\">E1 snapshot: seed="
      << in.seed << " step=" << in.step << " robot=(" << in.robot_x << "," << in.robot_y
      << ") m</text>\n";
    f << "<text x=\"" << ML << "\" y=\"30\" font-size=\"11\">frontier cells: total="
      << (in.stats ? in.stats->frontier_cells_total : 0)
      << " unreachable=" << (in.stats ? in.stats->frontier_cells_unreachable : 0)
      << " | clusters: before_size_filter="
      << (in.stats ? in.stats->clusters_before_size_filter : 0)
      << " dropped_small=" << (in.stats ? in.stats->dropped_small : 0)
      << " kept=" << (in.stats ? in.stats->kept : 0) << "</text>\n";
    f << "<text x=\"" << ML << "\" y=\"45\" font-size=\"11\">lambda=0.5 target: "
      << target_text(in.sel_l05) << " | lambda=0 target: " << target_text(in.sel_l0)
      << "</text>\n";

    // --- tri-state cells (row run-length merged rects) ---
    for (int r = 0; r < rows; ++r) {
        int c = 0;
        while (c < cols) {
            const CellState s = km.state(r, c);
            int c1 = c + 1;
            while (c1 < cols && km.state(r, c1) == s) ++c1;
            const double x = X(c * res);
            const double y = Y((r + 1) * res);
            f << "<rect x=\"" << x << "\" y=\"" << y << "\" width=\"" << (c1 - c) * res * S
              << "\" height=\"" << res * S << "\" fill=\"" << state_color(s) << "\"/>\n";
            c = c1;
        }
    }

    // --- unreachable frontier cells (magenta outline + cross) ---
    if (in.raw_mask && in.reach) {
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                const size_t i = static_cast<size_t>(r) * cols + c;
                if (!(*in.raw_mask)[i] || (*in.reach)[i]) continue;
                const double x = X(c * res) + 1.0;
                const double y = Y((r + 1) * res) + 1.0;
                const double w = res * S - 2.0;
                f << "<rect x=\"" << x << "\" y=\"" << y << "\" width=\"" << w << "\" height=\""
                  << w << "\" fill=\"none\" stroke=\"#ff00cc\" stroke-width=\"1.5\"/>\n";
                f << "<line x1=\"" << x << "\" y1=\"" << y << "\" x2=\"" << x + w << "\" y2=\""
                  << y + w << "\" stroke=\"#ff00cc\" stroke-width=\"1\"/>\n";
                f << "<line x1=\"" << x + w << "\" y1=\"" << y << "\" x2=\"" << x << "\" y2=\""
                  << y + w << "\" stroke=\"#ff00cc\" stroke-width=\"1\"/>\n";
            }
        }
    }

    // --- frontier clusters & representative points ---
    if (in.clusters) {
        for (const auto& cl : *in.clusters) {
            const char* color = kPalette[cl.id % kPaletteSize];
            for (const auto& rc : cl.cells) {
                f << "<rect x=\"" << X(rc.second * res) + 0.5 << "\" y=\""
                  << Y((rc.first + 1) * res) + 0.5 << "\" width=\"" << res * S - 1.0
                  << "\" height=\"" << res * S - 1.0 << "\" fill=\"" << color
                  << "\" fill-opacity=\"0.70\" stroke=\"" << color << "\" stroke-width=\"0.5\"/>\n";
            }
            f << "<circle cx=\"" << X(cl.rep_x) << "\" cy=\"" << Y(cl.rep_y)
              << "\" r=\"3.5\" fill=\"" << color << "\" stroke=\"#000000\" stroke-width=\"1\"/>\n";
            f << "<text x=\"" << X(cl.rep_x) + 6.0 << "\" y=\"" << Y(cl.rep_y) - 5.0
              << "\" font-size=\"10\" font-weight=\"bold\" fill=\"#000000\">" << cl.id
              << "</text>\n";
        }
    }

    // --- paths (cell-centre polylines) ---
    auto emit_path = [&](const std::vector<std::pair<int, int>>* p, const char* color,
                         const char* dash) {
        if (!p || p->empty()) return;
        f << "<polyline fill=\"none\" stroke=\"" << color << "\" stroke-width=\"2\"";
        if (dash && dash[0] != '\0') f << " stroke-dasharray=\"" << dash << "\"";
        f << " points=\"";
        for (const auto& rc : *p) {
            f << X((rc.second + 0.5) * res) << "," << Y((rc.first + 0.5) * res) << " ";
        }
        f << "\"/>\n";
    };
    emit_path(in.path_l0, "#d97706", "6,3");
    emit_path(in.path_l05, "#1d4ed8", "");

    // --- robot + sensing circle ---
    f << "<circle cx=\"" << X(in.robot_x) << "\" cy=\"" << Y(in.robot_y) << "\" r=\""
      << in.sensor_range * S
      << "\" fill=\"none\" stroke=\"#1d4ed8\" stroke-width=\"1\" stroke-dasharray=\"4,4\" "
         "stroke-opacity=\"0.6\"/>\n";
    f << "<circle cx=\"" << X(in.robot_x) << "\" cy=\"" << Y(in.robot_y)
      << "\" r=\"4.5\" fill=\"#1d4ed8\" stroke=\"#ffffff\" stroke-width=\"1\"/>\n";

    // --- map border & axes ---
    f << "<rect x=\"" << ML << "\" y=\"" << MT << "\" width=\"" << mapW << "\" height=\"" << mapH
      << "\" fill=\"none\" stroke=\"#000000\" stroke-width=\"1\"/>\n";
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

    // --- legend (two rows below the map) ---
    const double ly0 = MT + mapH + MB;
    auto leg_text = [&](double x, double y, const std::string& s) {
        f << "<text x=\"" << x << "\" y=\"" << y + 9.0 << "\" font-size=\"11\">" << s
          << "</text>\n";
    };
    // row 1
    double x0 = ML;
    f << "<rect x=\"" << x0 << "\" y=\"" << ly0 + 2 << "\" width=\"11\" height=\"11\" fill=\"#e3e3e3\"/>\n";
    leg_text(x0 + 16, ly0 + 2, "unknown");
    x0 += 150;
    f << "<rect x=\"" << x0 << "\" y=\"" << ly0 + 2
      << "\" width=\"11\" height=\"11\" fill=\"#ffffff\" stroke=\"#000000\"/>\n";
    leg_text(x0 + 16, ly0 + 2, "free");
    x0 += 130;
    f << "<rect x=\"" << x0 << "\" y=\"" << ly0 + 2 << "\" width=\"11\" height=\"11\" fill=\"#262626\"/>\n";
    leg_text(x0 + 16, ly0 + 2, "occupied");
    x0 += 150;
    f << "<rect x=\"" << x0 << "\" y=\"" << ly0 + 2
      << "\" width=\"11\" height=\"11\" fill=\"none\" stroke=\"#ff00cc\" stroke-width=\"1.5\"/>\n";
    f << "<line x1=\"" << x0 << "\" y1=\"" << ly0 + 2 << "\" x2=\"" << x0 + 11 << "\" y2=\""
      << ly0 + 13 << "\" stroke=\"#ff00cc\"/>\n";
    leg_text(x0 + 16, ly0 + 2, "unreachable frontier (filtered)");
    // row 2
    x0 = ML;
    f << "<rect x=\"" << x0 << "\" y=\"" << ly0 + 22 << "\" width=\"11\" height=\"11\" fill=\"#4363d8\" fill-opacity=\"0.7\"/>\n";
    leg_text(x0 + 16, ly0 + 22, "frontier cluster (id at rep)");
    x0 += 230;
    f << "<circle cx=\"" << x0 + 5 << "\" cy=\"" << ly0 + 27.5
      << "\" r=\"3.5\" fill=\"#4363d8\" stroke=\"#000000\"/>\n";
    leg_text(x0 + 16, ly0 + 22, "representative point");
    x0 += 190;
    f << "<circle cx=\"" << x0 + 5 << "\" cy=\"" << ly0 + 27.5
      << "\" r=\"4\" fill=\"#1d4ed8\"/>\n";
    leg_text(x0 + 16, ly0 + 22, "robot + R_sense");
    x0 += 170;
    f << "<line x1=\"" << x0 << "\" y1=\"" << ly0 + 27.5 << "\" x2=\"" << x0 + 20 << "\" y2=\""
      << ly0 + 27.5 << "\" stroke=\"#1d4ed8\" stroke-width=\"2\"/>\n";
    leg_text(x0 + 26, ly0 + 22, "path lambda=0.5");
    x0 += 150;
    f << "<line x1=\"" << x0 << "\" y1=\"" << ly0 + 27.5 << "\" x2=\"" << x0 + 20 << "\" y2=\""
      << ly0 + 27.5 << "\" stroke=\"#d97706\" stroke-width=\"2\" stroke-dasharray=\"6,3\"/>\n";
    leg_text(x0 + 26, ly0 + 22, "path lambda=0");

    f << "</svg>\n";
    return true;
}

// ---------------------------------------------------------------------------
// Snapshot container: map + robot + detection + both selections.
// ---------------------------------------------------------------------------
struct Snap {
    int seed;
    int step;
    double rx, ry;
    KnownMap map;
    std::vector<FrontierCluster> clusters;
    FrontierStats stats;
    std::vector<uint8_t> raw_mask;
    std::vector<uint8_t> reach;
    SelectionResult sel_l0;
    SelectionResult sel_l05;
    std::vector<std::pair<int, int>> path_l0;
    std::vector<std::pair<int, int>> path_l05;

    Snap(int sd, int st, double x, double y, const KnownMap& km)
        : seed(sd), step(st), rx(x), ry(y), map(km) {}
};

void set_state(KnownMap& km, int r, int c, CellState s) {
    if (s == FREE) {
        km.mark_free(r, c);
    } else if (s == OCCUPIED) {
        km.mark_occupied(r, c);
    }
}

// Two separate unknown blocks (3 cols x 4 rows) in an otherwise known-free map.
KnownMap make_two_block_map() {
    const int R = 12, C = 32;
    KnownMap km(C * kRes, R * kRes, kRes, kInflate);
    for (int r = 0; r < R; ++r) {
        for (int c = 0; c < C; ++c) {
            const bool unk_a = (r >= 4 && r <= 7 && c >= 4 && c <= 6);
            const bool unk_b = (r >= 4 && r <= 7 && c >= 26 && c <= 28);
            if (!unk_a && !unk_b) km.mark_free(r, c);
        }
    }
    km.refresh_planning();
    return km;
}

int test_argmin_j(const std::vector<GoalCandidate>& cands) {
    int best = 0;
    for (int i = 1; i < static_cast<int>(cands.size()); ++i) {
        const GoalCandidate& a = cands[static_cast<size_t>(i)];
        const GoalCandidate& b = cands[static_cast<size_t>(best)];
        if (a.J < b.J - 1e-12) {
            best = i;
        } else if (std::abs(a.J - b.J) <= 1e-12) {
            if (a.L < b.L - 1e-12) {
                best = i;
            } else if (std::abs(a.L - b.L) <= 1e-12 && a.cluster.id < b.cluster.id) {
                best = i;
            }
        }
    }
    return best;
}

}  // namespace

int main(int argc, char** argv) {
    std::string out_dir = "out/e1";
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--out") out_dir = argv[++i];
    }
    fs::create_directories(out_dir);

    const SensorConfig sensor;  // range 4 m, 360 rays, no noise
    const double kR = sensor.range;
    std::cout << "===== E1: frontier detection, clustering, target selection =====\n";
    std::cout << "params: lambda=0.5 (per-decision max normalization); min_frontier_size=3; "
                 "hysteresis=0.20; T_stuck=10 s; blacklist=30 s (temporary)\n";

    // ------------------------------------------------------------------
    // Real-map partial snapshots (seeds 1..6; seed 1 also gets a 3rd step)
    // ------------------------------------------------------------------
    std::vector<Snap> snaps;
    {
        const int seeds[6] = {1, 2, 3, 4, 5, 6};
        const double dens[6] = {0.12, 0.14, 0.16, 0.18, 0.12, 0.14};
        for (int k = 0; k < 6; ++k) {
            Simulator sim(seeds[k], dens[k], sensor);
            KnownMap km(kW, kH, kRes, kInflate);
            sim.scan(kSX, kSY, km);
            double rx = kSX, ry = kSY;
            std::vector<std::pair<double, double>> scan_pos = {{rx, ry}};
            const int max_step = (seeds[k] == 1) ? 3 : 2;
            for (int step = 1; step <= max_step; ++step) {
                km.refresh_planning();
                const auto robot_rc = km.world_to_grid(rx, ry);
                snaps.emplace_back(seeds[k], step, rx, ry, km);
                if (step == max_step) break;
                // Next scan position: reachable passable cell farthest from all
                // previous scan positions (tie: first row-major).
                std::vector<uint8_t> reach;
                explore::reachable_mask(km, robot_rc, reach);
                double best_d = -1.0;
                std::pair<int, int> best_rc{-1, -1};
                for (int r = 0; r < km.rows(); ++r) {
                    for (int c = 0; c < km.cols(); ++c) {
                        if (!reach[static_cast<size_t>(r) * km.cols() + c]) continue;
                        const auto w = km.grid_to_world(r, c);
                        double dmin = std::numeric_limits<double>::infinity();
                        for (const auto& p : scan_pos) {
                            dmin = std::min(dmin, std::hypot(w.first - p.first, w.second - p.second));
                        }
                        if (dmin > best_d) {
                            best_d = dmin;
                            best_rc = {r, c};
                        }
                    }
                }
                if (best_rc.first < 0) break;
                const auto w = km.grid_to_world(best_rc.first, best_rc.second);
                sim.scan(w.first, w.second, km);
                rx = w.first;
                ry = w.second;
                scan_pos.emplace_back(rx, ry);
            }
        }
    }
    std::cout << "partial-map snapshots: " << snaps.size() << " (6 seeds; seed 1 has 3 scan steps)\n";

    // ------------------------------------------------------------------
    // Gates G1..G3 over real snapshots + evaluate both selectors
    // ------------------------------------------------------------------
    long g1_bad = 0, g2_bad = 0, g3_bad = 0;
    long total_kept = 0, total_dropped_small = 0, total_unreach = 0, total_frontier = 0;
    long snaps_with_target = 0, snaps_multi = 0, snaps_diff_pick = 0;
    std::ofstream snap_csv(out_dir + "/snapshots.csv");
    snap_csv << "seed,step,robot_x,robot_y,robot_rc_r,robot_rc_c,frontier_total,"
                "frontier_unreachable,clusters_before,dropped_small,kept,"
                "lam05_cluster,lam05_size,lam05_L,lam05_G,lam05_J,"
                "lam0_cluster,lam0_size,lam0_L,lam0_G,lam0_J\n";

    for (size_t si = 0; si < snaps.size(); ++si) {
        Snap& s = snaps[si];
        KnownMap& km = s.map;
        km.refresh_planning();
        const auto robot_rc = km.world_to_grid(s.rx, s.ry);

        s.clusters = explore::detect_frontiers(km, robot_rc, 3, &s.stats);
        s.raw_mask = explore::frontier_mask(km);
        explore::reachable_mask(km, robot_rc, s.reach);

        // ---- G1: reference comparison + structural invariants ----
        {
            const RefClusters ref = ref_clusters(km, robot_rc, 3);
            bool ok = (ref.total == s.stats.frontier_cells_total) &&
                      (ref.unreachable == s.stats.frontier_cells_unreachable) &&
                      (ref.before == s.stats.clusters_before_size_filter) &&
                      (ref.dropped == s.stats.dropped_small) &&
                      (ref.clusters.size() == s.clusters.size());
            if (ok) {
                for (size_t i = 0; i < ref.clusters.size(); ++i) {
                    if (ref.clusters[i] != s.clusters[i].cells) {
                        ok = false;
                        break;
                    }
                }
            }
            if (!ok) ++g1_bad;

            std::vector<uint8_t> seen(static_cast<size_t>(km.rows()) * km.cols(), 0);
            for (const auto& cl : s.clusters) {
                if (cl.size() < 3) ++g1_bad;
                if (!std::is_sorted(cl.cells.begin(), cl.cells.end())) ++g1_bad;
                for (const auto& rc : cl.cells) {
                    const size_t i = static_cast<size_t>(rc.first) * km.cols() + rc.second;
                    if (seen[i]) ++g1_bad;
                    seen[i] = 1;
                    if (km.state(rc.first, rc.second) != FREE) ++g1_bad;
                    if (!s.raw_mask[i]) ++g1_bad;          // must be a raw frontier cell
                    if (!km.passable(rc.first, rc.second)) ++g1_bad;
                    if (!s.reach[i]) ++g1_bad;             // must be reachable
                }
            }
        }

        // ---- G2: representative point checks ----
        for (const auto& cl : s.clusters) {
            if (!std::binary_search(cl.cells.begin(), cl.cells.end(), cl.rep_cell)) ++g2_bad;
            if (km.state(cl.rep_cell.first, cl.rep_cell.second) != FREE) ++g2_bad;
            if (!km.passable(cl.rep_cell.first, cl.rep_cell.second)) ++g2_bad;
            // rep must be the cluster cell nearest to the centroid (ties: row-major)
            double best_d2 = std::numeric_limits<double>::infinity();
            std::pair<int, int> best_rc{-1, -1};
            for (const auto& rc : cl.cells) {
                const double dx = (rc.second + 0.5) * kRes - cl.centroid_x;
                const double dy = (rc.first + 0.5) * kRes - cl.centroid_y;
                const double d2 = dx * dx + dy * dy;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_rc = rc;
                }
            }
            if (best_rc != cl.rep_cell) ++g2_bad;
            const auto w = km.grid_to_world(cl.rep_cell.first, cl.rep_cell.second);
            if (std::abs(w.first - cl.rep_x) > 1e-12 || std::abs(w.second - cl.rep_y) > 1e-12) {
                ++g2_bad;
            }
            if (!explore::astar(km.plan_grid_map(), robot_rc, cl.rep_cell).found) ++g2_bad;
        }

        // ---- Evaluate selectors (fresh state each snapshot) ----
        GoalSelectorParams p0;
        p0.lambda = 0.0;
        GoalSelectorParams p5;
        GoalSelector sel0(p0);
        GoalSelector sel5(p5);
        s.sel_l0 = sel0.select(km, robot_rc, 0.0, kR);
        s.sel_l05 = sel5.select(km, robot_rc, 0.0, kR);
        auto path_for = [&](const SelectionResult& r) {
            std::vector<std::pair<int, int>> path;
            if (r.has_target) {
                const auto ar = explore::astar(km.plan_grid_map(), robot_rc,
                                               r.target.cluster.rep_cell);
                if (ar.found) path = ar.path;
            }
            return path;
        };
        s.path_l0 = path_for(s.sel_l0);
        s.path_l05 = path_for(s.sel_l05);

        // ---- G3: selection correctness ----
        for (const auto& cand : s.sel_l0.candidates) {
            if (brute_force_gain(km, cand.cluster.rep_x, cand.cluster.rep_y, kR) != cand.G) {
                ++g3_bad;
            }
        }
        if (s.sel_l0.candidates.empty()) {
            if (s.sel_l0.has_target) ++g3_bad;
        } else {
            if (!s.sel_l0.has_target) ++g3_bad;
            double min_l = std::numeric_limits<double>::infinity();
            double min_j = std::numeric_limits<double>::infinity();
            for (const auto& c : s.sel_l0.candidates) {
                min_l = std::min(min_l, c.L);
                min_j = std::min(min_j, c.J);
            }
            if (std::abs(s.sel_l0.target.L - min_l) > 1e-9) ++g3_bad;
            if (std::abs(s.sel_l0.target.J - min_j) > 1e-9) ++g3_bad;
        }
        if (s.sel_l05.candidates.empty()) {
            if (s.sel_l05.has_target) ++g3_bad;
        } else {
            if (!s.sel_l05.has_target) ++g3_bad;
            double min_j = std::numeric_limits<double>::infinity();
            for (const auto& c : s.sel_l05.candidates) min_j = std::min(min_j, c.J);
            if (std::abs(s.sel_l05.target.J - min_j) > 1e-9) ++g3_bad;
        }
        if (s.sel_l05.has_target) ++snaps_with_target;
        if (s.sel_l05.candidates.size() >= 2) ++snaps_multi;
        if (s.sel_l05.has_target && s.sel_l0.has_target &&
            s.sel_l05.target.cluster.rep_cell != s.sel_l0.target.cluster.rep_cell) {
            ++snaps_diff_pick;
        }

        total_kept += s.stats.kept;
        total_dropped_small += s.stats.dropped_small;
        total_unreach += s.stats.frontier_cells_unreachable;
        total_frontier += s.stats.frontier_cells_total;

        // ---- CSV row ----
        snap_csv << s.seed << "," << s.step << "," << std::fixed << std::setprecision(2) << s.rx
                 << "," << s.ry << "," << robot_rc.first << "," << robot_rc.second << ","
                 << s.stats.frontier_cells_total << "," << s.stats.frontier_cells_unreachable << ","
                 << s.stats.clusters_before_size_filter << "," << s.stats.dropped_small << ","
                 << s.stats.kept << ",";
        auto write_sel = [&](const SelectionResult& r, bool last) {
            if (r.has_target) {
                snap_csv << r.target.cluster.id << "," << r.target.cluster.size() << ","
                         << std::setprecision(4) << r.target.L << "," << r.target.G << ","
                         << r.target.J;
            } else {
                snap_csv << ",,,,";
            }
            snap_csv << (last ? "\n" : ",");
        };
        snap_csv << std::setprecision(2);
        write_sel(s.sel_l05, false);
        write_sel(s.sel_l0, true);

        std::cout << "[snap seed=" << s.seed << " step=" << s.step << "] robot=(" << s.rx << ","
                  << s.ry << ") frontier=" << s.stats.frontier_cells_total << " unreach="
                  << s.stats.frontier_cells_unreachable << " clusters(before/small/kept)="
                  << s.stats.clusters_before_size_filter << "/" << s.stats.dropped_small << "/"
                  << s.stats.kept << " | lam0.5=" << target_text(&s.sel_l05)
                  << " | lam0=" << target_text(&s.sel_l0) << "\n";

        // ---- SVG figures for seeds 1..3 (fixed snapshots) ----
        if (s.seed <= 3) {
            SvgInput in;
            in.seed = s.seed;
            in.step = s.step;
            in.robot_x = s.rx;
            in.robot_y = s.ry;
            in.sensor_range = kR;
            in.map = &s.map;
            in.clusters = &s.clusters;
            in.stats = &s.stats;
            in.raw_mask = &s.raw_mask;
            in.reach = &s.reach;
            in.sel_l05 = &s.sel_l05;
            in.sel_l0 = &s.sel_l0;
            in.path_l05 = &s.path_l05;
            in.path_l0 = &s.path_l0;
            const std::string svg_path =
                out_dir + "/seed" + std::to_string(s.seed) + "_step" + std::to_string(s.step) +
                ".svg";
            if (!write_svg(svg_path, in)) std::cout << "  (failed to write " << svg_path << ")\n";
        }
    }

    // ------------------------------------------------------------------
    // G4: unreachable frontiers must be filtered (synthetic maps)
    // ------------------------------------------------------------------
    long g4_bad = 0;
    long s1_total = 0, s1_unreach = 0, s1_kept = -1;
    long s2_total = 0, s2_unreach = 0, s2_kept = -1;
    long s3_total = 0, s3_unreach = 0, s3_kept = -1, s3_kept_size = -1;
    {
        // S1: FREE pocket inside a known-OCCUPIED ring, UNKNOWN block inside
        // the pocket -> frontier cells exist in the pocket but are unreachable.
        const int R = 12, C = 20;
        KnownMap km(C * kRes, R * kRes, kRes, kInflate);
        for (int r = 0; r < R; ++r) {
            for (int c = 0; c < C; ++c) {
                const bool ring = (r >= 2 && r <= 9 && c >= 10 && c <= 17) &&
                                  (r == 2 || r == 9 || c == 10 || c == 17);
                const bool unk = (r >= 3 && r <= 8 && c >= 14 && c <= 16);
                if (ring) {
                    set_state(km, r, c, OCCUPIED);
                } else if (!unk) {
                    set_state(km, r, c, FREE);
                }
            }
        }
        km.refresh_planning();
        FrontierStats st;
        const auto cl = explore::detect_frontiers(km, {6, 2}, 3, &st);
        GoalSelector sel;
        const auto res = sel.select(km, {6, 2}, 0.0, kR);
        s1_total = st.frontier_cells_total;
        s1_unreach = st.frontier_cells_unreachable;
        s1_kept = st.kept;
        const bool ok = st.frontier_cells_total > 0 &&
                        st.frontier_cells_unreachable == st.frontier_cells_total &&
                        st.kept == 0 && cl.empty() && !res.has_target;
        if (!ok) ++g4_bad;
    }
    {
        // S2: known-OCCUPIED wall across the whole map; UNKNOWN block on the
        // far side -> frontier ring exists but is unreachable from the robot.
        const int R = 12, C = 20;
        KnownMap km(C * kRes, R * kRes, kRes, kInflate);
        for (int r = 0; r < R; ++r) {
            for (int c = 0; c < C; ++c) {
                const bool wall = (c == 6);
                const bool unk = (r >= 3 && r <= 8 && c >= 12 && c <= 17);
                if (wall) {
                    set_state(km, r, c, OCCUPIED);
                } else if (!unk) {
                    set_state(km, r, c, FREE);
                }
            }
        }
        km.refresh_planning();
        FrontierStats st;
        const auto cl = explore::detect_frontiers(km, {6, 2}, 3, &st);
        GoalSelector sel;
        const auto res = sel.select(km, {6, 2}, 0.0, kR);
        s2_total = st.frontier_cells_total;
        s2_unreach = st.frontier_cells_unreachable;
        s2_kept = st.kept;
        const bool ok = st.frontier_cells_total > 0 &&
                        st.frontier_cells_unreachable == st.frontier_cells_total &&
                        st.kept == 0 && cl.empty() && !res.has_target;
        if (!ok) ++g4_bad;
    }
    {
        // S3: wall + far-side UNKNOWN block (unreachable ring) AND a near-side
        // UNKNOWN block (reachable ring): only the reachable cluster is kept.
        const int R = 12, C = 20;
        KnownMap km(C * kRes, R * kRes, kRes, kInflate);
        for (int r = 0; r < R; ++r) {
            for (int c = 0; c < C; ++c) {
                const bool wall = (c == 6);
                const bool unk_right = (r >= 3 && r <= 8 && c >= 12 && c <= 17);
                const bool unk_left = (r >= 9 && r <= 10 && c >= 0 && c <= 2);
                if (wall) {
                    set_state(km, r, c, OCCUPIED);
                } else if (!unk_right && !unk_left) {
                    set_state(km, r, c, FREE);
                }
            }
        }
        km.refresh_planning();
        FrontierStats st;
        const auto cl = explore::detect_frontiers(km, {6, 2}, 3, &st);
        GoalSelector sel;
        const auto res = sel.select(km, {6, 2}, 0.0, kR);
        s3_total = st.frontier_cells_total;
        s3_unreach = st.frontier_cells_unreachable;
        s3_kept = st.kept;
        s3_kept_size = cl.empty() ? -1 : cl[0].size();
        bool ok = st.frontier_cells_unreachable > 0 && st.kept == 1 && cl.size() == 1 &&
                  res.has_target;
        // Every kept cell must be on the near (left) side of the wall.
        for (const auto& clu : cl) {
            for (const auto& rc : clu.cells) {
                if (rc.second >= 6) ok = false;
            }
        }
        if (!ok) ++g4_bad;
    }
    std::cout << "\n[G4 unreachable filtering]\n";
    std::cout << "  S1 enclosed pocket : raw=" << s1_total << " unreach=" << s1_unreach
              << " kept=" << s1_kept << " (expect raw>0, unreach==raw, kept=0)\n";
    std::cout << "  S2 wall-separated  : raw=" << s2_total << " unreach=" << s2_unreach
              << " kept=" << s2_kept << " (expect raw>0, unreach==raw, kept=0)\n";
    std::cout << "  S3 mixed           : raw=" << s3_total << " unreach=" << s3_unreach
              << " kept=" << s3_kept << " kept_size=" << s3_kept_size
              << " (expect kept=1, only near-side cluster)\n";

    // ------------------------------------------------------------------
    // T1: min_frontier_size filter (3-cell corner cluster)
    // ------------------------------------------------------------------
    long t1_bad = 0;
    long t1_size3 = -1, t1_size4_kept = -1, t1_size4_dropped = -1;
    {
        const int R = 12, C = 12;
        KnownMap km(C * kRes, R * kRes, kRes, kInflate);
        for (int r = 0; r < R; ++r) {
            for (int c = 0; c < C; ++c) {
                if (r == 0 && c == 0) continue;  // single UNKNOWN corner cell
                set_state(km, r, c, FREE);
            }
        }
        km.refresh_planning();
        FrontierStats st3;
        const auto c3 = explore::detect_frontiers(km, {6, 6}, 3, &st3);
        FrontierStats st4;
        const auto c4 = explore::detect_frontiers(km, {6, 6}, 4, &st4);
        GoalSelectorParams p;
        p.min_frontier_size = 4;
        GoalSelector sel(p);
        const auto r = sel.select(km, {6, 6}, 0.0, kR);
        t1_size3 = c3.empty() ? -1 : c3[0].size();
        t1_size4_kept = st4.kept;
        t1_size4_dropped = st4.dropped_small;
        const bool ok = c3.size() == 1 && c3[0].size() == 3 && st3.kept == 1 &&
                        st3.dropped_small == 0 && c4.empty() && st4.clusters_before_size_filter == 1 &&
                        st4.dropped_small == 1 && st4.kept == 0 && !r.has_target;
        if (!ok) ++t1_bad;
    }

    // ------------------------------------------------------------------
    // T2: hysteresis rule while the robot moves from near cluster A to B
    // ------------------------------------------------------------------
    long t2_bad = 0, t2_hyst_kept = 0, t2_switches = 0, t2_steps = 0;
    int t2_final_target = -1;
    {
        const KnownMap km = make_two_block_map();
        GoalSelector sel;  // defaults: lambda 0.5, hysteresis 0.2
        const auto first = sel.select(km, {2, 1}, 0.0, kR);
        if (!(first.has_target && first.first_acquisition && first.target.cluster.id == 0)) {
            ++t2_bad;
        }
        for (int col = 2; col <= 24; ++col) {
            const double t = 0.05 * (col - 1);
            const auto res = sel.select(km, {2, col}, t, kR);
            ++t2_steps;
            if (!res.has_target) {
                ++t2_bad;
                continue;
            }
            const int bi = test_argmin_j(res.candidates);
            int ti = -1;
            for (int i = 0; i < static_cast<int>(res.candidates.size()); ++i) {
                if (res.candidates[static_cast<size_t>(i)].cluster.id == res.target.cluster.id) {
                    ti = i;
                }
            }
            if (ti < 0) {
                ++t2_bad;
                continue;
            }
            if (res.switched) {
                ++t2_switches;
                if (res.target.cluster.id != res.candidates[static_cast<size_t>(bi)].cluster.id) {
                    ++t2_bad;
                }
            } else if (ti != bi) {
                // Kept the old target although another candidate is better:
                // allowed only if the 20% hysteresis threshold is not met.
                const double cj = res.candidates[static_cast<size_t>(ti)].J_shift;
                const double bj = res.candidates[static_cast<size_t>(bi)].J_shift;
                if (bj < (1.0 - 0.2) * cj - 1e-12) {
                    ++t2_bad;
                } else {
                    ++t2_hyst_kept;
                }
            }
        }
        t2_final_target = sel.has_target() ? sel.target().cluster.id : -1;
        if (t2_final_target != 1 || t2_switches < 1) ++t2_bad;
    }

    // ------------------------------------------------------------------
    // T3: stuck detection (10 s) -> temporary blacklist (30 s) lifecycle
    // ------------------------------------------------------------------
    long t3_bad = 0;
    {
        const KnownMap km = make_two_block_map();
        GoalSelector sel;
        const auto r0 = sel.select(km, {2, 2}, 0.0, kR);
        if (!(r0.has_target && r0.first_acquisition && r0.target.cluster.id == 0)) ++t3_bad;
        const auto r5 = sel.select(km, {2, 2}, 5.0, kR);
        if (!(r5.has_target && !r5.switched && r5.reason == "keep_current" &&
              !r5.blacklisted_event)) {
            ++t3_bad;
        }
        const auto r10 = sel.select(km, {2, 2}, 10.01, kR);
        if (!(r10.has_target && r10.switched && r10.blacklisted_event &&
              r10.target.cluster.id == 1 && r10.reason == "reselect_after_blacklist")) {
            ++t3_bad;
        }
        if (sel.blacklist_count() != 1) ++t3_bad;
        else {
            const auto& ev = sel.blacklist_history()[0];
            if (!(ev.reason == "stuck" && std::abs(ev.time - 10.01) < 1e-9 &&
                  ev.cluster_size == 18 && std::abs(ev.expires - 40.01) < 1e-9)) {
                ++t3_bad;
            }
            const auto erc = km.world_to_grid(ev.x, ev.y);
            if (!(erc.first >= 3 && erc.first <= 8 && erc.second >= 3 && erc.second <= 7)) {
                ++t3_bad;
            }
        }
        const auto r10b = sel.select(km, {2, 2}, 10.02, kR);
        if (!(r10b.has_target && !r10b.switched && r10b.reason == "keep_current")) ++t3_bad;
        const auto r20 = sel.select(km, {2, 2}, 20.03, kR);
        if (!(!r20.has_target && r20.blacklisted_event && sel.blacklist_count() == 2 &&
              r20.reason == "blacklisted_no_candidates")) {
            ++t3_bad;
        }
        const auto r41 = sel.select(km, {2, 2}, 41.0, kR);
        if (!(r41.has_target && r41.target.cluster.id == 0 &&
              sel.active_blacklist_entries() == 1)) {
            ++t3_bad;
        }
        if (sel.switch_count() != 2) ++t3_bad;
    }

    // ------------------------------------------------------------------
    // T4: report_plan_failure -> temporary blacklist -> reselect other target
    // ------------------------------------------------------------------
    long t4_bad = 0;
    {
        const KnownMap km = make_two_block_map();
        GoalSelector sel;
        const auto r0 = sel.select(km, {2, 2}, 0.0, kR);
        if (!(r0.has_target && r0.target.cluster.id == 0)) ++t4_bad;
        sel.report_plan_failure(1.0);
        if (!(!sel.has_target() && sel.blacklist_count() == 1 &&
              sel.blacklist_history()[0].reason == "plan_fail")) {
            ++t4_bad;
        }
        const auto r2 = sel.select(km, {2, 2}, 2.0, kR);
        if (!(r2.has_target && r2.target.cluster.id == 1 && r2.switched &&
              r2.reason == "reselect_after_blacklist")) {
            ++t4_bad;
        }
    }

    // ------------------------------------------------------------------
    // Summary
    // ------------------------------------------------------------------
    const bool g1_pass = (g1_bad == 0);
    const bool g2_pass = (g2_bad == 0);
    const bool g3_pass = (g3_bad == 0);
    const bool g4_pass = (g4_bad == 0);
    const bool t1_pass = (t1_bad == 0);
    const bool t2_pass = (t2_bad == 0);
    const bool t3_pass = (t3_bad == 0);
    const bool t4_pass = (t4_bad == 0);

    std::cout << "\n----- E1 results -----\n";
    std::cout << "G1 frontier detection/clustering vs reference : bad=" << g1_bad << " over "
              << snaps.size() << " snapshots (kept clusters=" << total_kept
              << ", dropped_small=" << total_dropped_small
              << ", raw frontier cells=" << total_frontier
              << ", unreachable=" << total_unreach << ") => " << (g1_pass ? "PASS" : "FAIL")
              << "\n";
    std::cout << "G2 representative passable & A*-reachable : violations=" << g2_bad
              << " over " << total_kept << " clusters => " << (g2_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G3 selection (lambda=0 -> min L, lambda=0.5 -> min J, gain check) : violations="
              << g3_bad << " over " << snaps.size() << " snapshots (" << snaps_with_target
              << " with target, " << snaps_multi << " with >=2 candidates, " << snaps_diff_pick
              << " where lambda=0.5 picks a different cluster than lambda=0) => "
              << (g3_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G4 unreachable frontiers filtered : violations=" << g4_bad
              << " (S1/S2/S3) => " << (g4_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "T1 min_frontier_size filter : bad=" << t1_bad << " (size@3=" << t1_size3
              << ", kept@4=" << t1_size4_kept << ", dropped_small@4=" << t1_size4_dropped
              << ") => " << (t1_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "T2 hysteresis rule : bad=" << t2_bad << " (steps=" << t2_steps
              << ", kept_by_hysteresis=" << t2_hyst_kept << ", switches=" << t2_switches
              << ", final_target=#" << t2_final_target << ") => " << (t2_pass ? "PASS" : "FAIL")
              << "\n";
    std::cout << "T3 stuck/blacklist lifecycle : bad=" << t3_bad << " => "
              << (t3_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "T4 plan-failure blacklist : bad=" << t4_bad << " => "
              << (t4_pass ? "PASS" : "FAIL") << "\n";

    const int ngates = 4;
    const int npass = (g1_pass ? 1 : 0) + (g2_pass ? 1 : 0) + (g3_pass ? 1 : 0) +
                      (g4_pass ? 1 : 0);
    std::cout << "\nE1 summary: " << npass << "/" << ngates << " gates PASS (extra checks: "
              << ((t1_pass ? 1 : 0) + (t2_pass ? 1 : 0) + (t3_pass ? 1 : 0) + (t4_pass ? 1 : 0))
              << "/4)\n";

    std::ofstream csv(out_dir + "/e1_summary.csv");
    csv << "gate,name,pass,detail\n";
    csv << "G1,frontier_clustering_vs_reference," << (g1_pass ? 1 : 0) << ",\"bad=" << g1_bad
        << ";snapshots=" << snaps.size() << ";kept_clusters=" << total_kept
        << ";dropped_small=" << total_dropped_small << ";frontier_cells=" << total_frontier
        << ";unreachable_cells=" << total_unreach << "\"\n";
    csv << "G2,representative_passable_reachable," << (g2_pass ? 1 : 0) << ",\"violations="
        << g2_bad << ";clusters=" << total_kept << "\"\n";
    csv << "G3,selection_lambda0_nearest," << (g3_pass ? 1 : 0) << ",\"violations=" << g3_bad
        << ";snapshots=" << snaps.size() << ";with_target=" << snaps_with_target
        << ";multi_candidate=" << snaps_multi << ";different_pick=" << snaps_diff_pick << "\"\n";
    csv << "G4,unreachable_frontier_filtered," << (g4_pass ? 1 : 0) << ",\"violations=" << g4_bad
        << ";S1_raw=" << s1_total << ";S1_unreach=" << s1_unreach << ";S1_kept=" << s1_kept
        << ";S2_raw=" << s2_total << ";S2_unreach=" << s2_unreach << ";S2_kept=" << s2_kept
        << ";S3_raw=" << s3_total << ";S3_unreach=" << s3_unreach << ";S3_kept=" << s3_kept
        << "\"\n";
    csv << "EXPLAN,min_frontier_size_filter," << (t1_pass ? 1 : 0) << ",\"bad=" << t1_bad
        << ";size_at_3=" << t1_size3 << ";kept_at_4=" << t1_size4_kept
        << ";dropped_small_at_4=" << t1_size4_dropped << "\"\n";
    csv << "EXPLAN,hysteresis_rule," << (t2_pass ? 1 : 0) << ",\"bad=" << t2_bad
        << ";steps=" << t2_steps << ";kept_by_hysteresis=" << t2_hyst_kept
        << ";switches=" << t2_switches << ";final_target=" << t2_final_target << "\"\n";
    csv << "EXPLAN,stuck_blacklist_lifecycle," << (t3_pass ? 1 : 0) << ",\"bad=" << t3_bad
        << "\"\n";
    csv << "EXPLAN,plan_failure_blacklist," << (t4_pass ? 1 : 0) << ",\"bad=" << t4_bad
        << "\"\n";

    return (g1_pass && g2_pass && g3_pass && g4_pass) ? 0 : 1;
}
