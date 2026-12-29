// E0 verification: hidden truth + 2D lidar + tri-state map.
// Gates (docs/task_spec.md section 9, E0):
//   G1  known-free cells on truth obstacles = 0 (6 seeds, several positions)
//   G2  every known-occupied cell is truth-occupied; zero observation conflicts
//   G3  rays never penetrate walls (narrow gap / obstacle corners)
//   G4  cells beyond sensor range stay UNKNOWN
// Extra: planning-map semantics (UNKNOWN non-traversable; only OCCUPIED inflated).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "explore_core/grid_map.hpp"
#include "explore_core/known_map.hpp"
#include "explore_core/simulator.hpp"

namespace fs = std::filesystem;
using explore::CellState;
using explore::GridMap;
using explore::KnownMap;
using explore::SensorConfig;
using explore::Simulator;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kW = 20.0;
constexpr double kH = 10.0;
constexpr double kRes = 0.2;
constexpr double kSX = 1.5;
constexpr double kSY = 1.5;
constexpr double kInflate = 0.4;

struct RangeStats {
    long known = 0;
    long beyond_known = 0;
    long far_cells = 0;
    long far_unknown = 0;
};

double dist_point_to_cell(double px, double py, int r, int c, double res) {
    const double x0 = c * res, x1 = (c + 1) * res;
    const double y0 = r * res, y1 = (r + 1) * res;
    const double dx = (px < x0) ? (x0 - px) : ((px > x1) ? (px - x1) : 0.0);
    const double dy = (py < y0) ? (y0 - py) : ((py > y1) ? (py - y1) : 0.0);
    return std::hypot(dx, dy);
}

RangeStats range_stats(const KnownMap& km, double px, double py, double range) {
    RangeStats st;
    for (int r = 0; r < km.rows(); ++r) {
        for (int c = 0; c < km.cols(); ++c) {
            const double d = dist_point_to_cell(px, py, r, c, km.resolution());
            const CellState s = km.state(r, c);
            if (s != explore::UNKNOWN) {
                ++st.known;
                if (d > range + 1e-9) ++st.beyond_known;
            }
            if (d > range + 1e-9) {
                ++st.far_cells;
                if (s == explore::UNKNOWN) ++st.far_unknown;
            }
        }
    }
    return st;
}

bool write_state_csv(const std::string& path, const KnownMap& km) {
    std::ofstream f(path);
    if (!f) return false;
    for (int r = 0; r < km.rows(); ++r) {
        for (int c = 0; c < km.cols(); ++c) {
            f << static_cast<int>(km.state(r, c));
            f << (c + 1 < km.cols() ? ',' : '\n');
        }
    }
    return true;
}

GridMap make_truth(int rows, int cols, double res) {
    return GridMap(cols * res, rows * res, res);
}

void set_occ(GridMap& gm, int r, int c) {
    gm.grid[static_cast<size_t>(r) * gm.cols + c] = 1;
}

std::pair<double, double> cell_center(int r, int c, double res) {
    return {(c + 0.5) * res, (r + 0.5) * res};
}

// Entry distance of a ray into the closed rectangle of cell (r, c); +inf if
// the ray never intersects it. Used to order oracle hits along the ray.
double ray_cell_entry(double x, double y, double dx, double dy, int r, int c, double res) {
    const double inf = std::numeric_limits<double>::infinity();
    const double x0 = c * res, x1 = (c + 1) * res;
    const double y0 = r * res, y1 = (r + 1) * res;
    double tmin = 0.0, tmax = inf;
    if (std::abs(dx) < 1e-15) {
        if (x < x0 || x > x1) return inf;
    } else {
        double t0 = (x0 - x) / dx, t1 = (x1 - x) / dx;
        if (t0 > t1) std::swap(t0, t1);
        tmin = std::max(tmin, t0);
        tmax = std::min(tmax, t1);
    }
    if (std::abs(dy) < 1e-15) {
        if (y < y0 || y > y1) return inf;
    } else {
        double t0 = (y0 - y) / dy, t1 = (y1 - y) / dy;
        if (t0 > t1) std::swap(t0, t1);
        tmin = std::max(tmin, t0);
        tmax = std::min(tmax, t1);
    }
    if (tmax < tmin - 1e-12) return inf;
    return tmin;
}

}  // namespace

int main(int argc, char** argv) {
    std::string out_dir = "out/e0";
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--out") out_dir = argv[++i];
    }
    fs::create_directories(out_dir);

    const explore::SensorConfig sensor;  // range 4 m, 360 rays, no noise

    std::cout << "===== E0: hidden truth + sensor + tri-state map =====\n";
    std::cout << "sensor: range=" << sensor.range << " m, rays=" << sensor.num_rays
              << ", dtheta=" << 2.0 * kPi / sensor.num_rays << " rad (limit "
              << 0.5 * kRes / sensor.range << ")\n";

    // ---------- Real maps (seeds 1..6): G1, G2, G4 + plan semantics ----------
    const int seeds[6] = {1, 2, 3, 4, 5, 6};
    const double densities[6] = {0.12, 0.14, 0.16, 0.18, 0.12, 0.14};

    long g1_bad = 0, g2_bad = 0, g_conf = 0, g_plan_bad = 0;
    long g4_beyond = 0, g4_far_cells = 0, g4_far_unknown = 0, g4_known = 0;
    long n_scans = 0, n_positions = 0;
    long known_free_total = 0, known_occ_total = 0;
    std::vector<std::pair<double, double>> seed1_positions;

    for (int k = 0; k < 6; ++k) {
        Simulator sim(seeds[k], densities[k], sensor);
        const auto& mi = sim.map_info();
        std::cout << "[map] seed=" << seeds[k] << " density=" << densities[k]
                  << " attempt=" << mi.attempt << " rects=" << mi.num_rects
                  << " actual_density=" << mi.actual_density
                  << " truth_obstacles=" << sim.truth_occupied_count() << "\n";

        KnownMap km(kW, kH, kRes, kInflate);
        // Initial free space comes from the first sensor scan at the start point.
        sim.scan(kSX, kSY, km);
        ++n_scans;
        ++n_positions;
        {
            KnownMap fresh(kW, kH, kRes, kInflate);
            sim.scan(kSX, kSY, fresh);
            const RangeStats rs = range_stats(fresh, kSX, kSY, sensor.range);
            g4_beyond += rs.beyond_known;
            g4_far_cells += rs.far_cells;
            g4_far_unknown += rs.far_unknown;
            g4_known += rs.known;
            if (seeds[k] == 1) seed1_positions.emplace_back(kSX, kSY);
        }

        // Additional scan positions spread over currently known-free cells.
        std::vector<std::pair<int, int>> free_cells;
        for (int r = 0; r < km.rows(); ++r) {
            for (int c = 0; c < km.cols(); ++c) {
                if (km.state(r, c) == explore::FREE) free_cells.emplace_back(r, c);
            }
        }
        std::vector<std::pair<int, int>> picks;
        const int want = 10;
        for (int j = 1; j <= want && !free_cells.empty(); ++j) {
            const size_t idx = (free_cells.size() * static_cast<size_t>(j)) /
                               static_cast<size_t>(want + 1);
            picks.push_back(free_cells[std::min(idx, free_cells.size() - 1)]);
        }
        std::sort(picks.begin(), picks.end());
        picks.erase(std::unique(picks.begin(), picks.end()), picks.end());

        for (const auto& rc : picks) {
            const auto [px, py] = km.grid_to_world(rc.first, rc.second);
            sim.scan(px, py, km);
            ++n_scans;
            ++n_positions;
            KnownMap fresh(kW, kH, kRes, kInflate);
            sim.scan(px, py, fresh);
            const RangeStats rs = range_stats(fresh, px, py, sensor.range);
            g4_beyond += rs.beyond_known;
            g4_far_cells += rs.far_cells;
            g4_far_unknown += rs.far_unknown;
            g4_known += rs.known;
            if (seeds[k] == 1) seed1_positions.emplace_back(px, py);
        }

        g1_bad += sim.known_free_on_truth_obstacle(km);
        g2_bad += sim.known_occupied_on_truth_free(km);
        g_conf += km.conflicts();
        known_free_total += km.count(explore::FREE);
        known_occ_total += km.count(explore::OCCUPIED);

        // Planning-map semantics: passable implies FREE (no unknown/occupied).
        km.refresh_planning();
        long plan_bad = 0;
        long free_blocked = 0;
        for (int r = 0; r < km.rows(); ++r) {
            for (int c = 0; c < km.cols(); ++c) {
                const bool pass = km.passable(r, c);
                const CellState s = km.state(r, c);
                if (pass && s != explore::FREE) ++plan_bad;
                if (!pass && s == explore::FREE) ++free_blocked;
            }
        }
        g_plan_bad += plan_bad;

        write_state_csv(out_dir + "/seed" + std::to_string(seeds[k]) + "_known.csv", km);
        std::cout << "  scans=" << (1 + picks.size()) << " known_free=" << km.count(explore::FREE)
                  << " known_occ=" << km.count(explore::OCCUPIED)
                  << " conflicts=" << km.conflicts() << " plan_bad=" << plan_bad
                  << " free_but_inflated_blocked=" << free_blocked << "\n";
    }

    // ---------- G3: no wall penetration (narrow gap + corners) ----------
    const double sres = 0.2;
    const int S = 25;  // 5 m x 5 m synthetic maps
    explore::SensorConfig ssensor;  // same: range 4 m, 360 rays
    long g3_cons_bad = 0, g3_conf = 0, g3_shadow_viol = 0;
    long behind_A = 0, shadow_known_B = 0, behind_known_B = 0;
    long behind_C = 0;

    // Scenario A: solid vertical wall at col 12 (all rows).
    {
        GridMap truth = make_truth(S, S, sres);
        for (int r = 0; r < S; ++r) set_occ(truth, r, 12);
        Simulator sim = Simulator::from_truth(truth, ssensor);
        const std::vector<std::pair<int, int>> pos = {
            {4, 4}, {12, 4}, {20, 4}, {6, 8}, {12, 8}, {18, 6}};
        for (const auto& rc : pos) {
            const auto [px, py] = cell_center(rc.first, rc.second, sres);
            KnownMap km(5.0, 5.0, sres, kInflate);
            sim.scan(px, py, km);
            g3_conf += km.conflicts();
            g3_cons_bad += sim.known_free_on_truth_obstacle(km) +
                           sim.known_occupied_on_truth_free(km);
            for (int r = 0; r < S; ++r) {
                for (int c = 13; c < S; ++c) {
                    if (km.state(r, c) != explore::UNKNOWN) ++behind_A;
                }
            }
        }
        std::cout << "[G3-A solid wall] positions=" << pos.size()
                  << " behind_wall_known=" << behind_A << " (exp 0)\n";
    }

    // Scenario B: wall at col 12 with a single-cell gap at row 12.
    {
        GridMap truth = make_truth(S, S, sres);
        for (int r = 0; r < S; ++r) {
            if (r != 12) set_occ(truth, r, 12);
        }
        Simulator sim = Simulator::from_truth(truth, ssensor);
        const std::vector<std::pair<int, int>> cons_pos = {
            {12, 4}, {4, 6}, {20, 6}, {12, 8}};
        for (const auto& rc : cons_pos) {
            const auto [px, py] = cell_center(rc.first, rc.second, sres);
            KnownMap km(5.0, 5.0, sres, kInflate);
            sim.scan(px, py, km);
            g3_conf += km.conflicts();
            g3_cons_bad += sim.known_free_on_truth_obstacle(km) +
                           sim.known_occupied_on_truth_free(km);
        }
        // Deep-shadow assertion for sensor at cell (row 12, col 4): the angular
        // cone through the 1-cell gap can only reach rows 11..13 behind the
        // wall within range 4 m, so rows <=10 and >=15 must stay UNKNOWN.
        const auto [px, py] = cell_center(12, 4, sres);
        KnownMap km(5.0, 5.0, sres, kInflate);
        sim.scan(px, py, km);
        for (int r = 0; r < S; ++r) {
            for (int c = 13; c < S; ++c) {
                const bool known = km.state(r, c) != explore::UNKNOWN;
                if (known) ++behind_known_B;
                if ((r <= 10 || r >= 15) && known) ++shadow_known_B;
            }
        }
        std::cout << "[G3-B gap wall] sensor=(row 12,col 4) behind_known=" << behind_known_B
                  << " deep_shadow_known=" << shadow_known_B << " (exp 0)\n";
    }

    // Scenario C: 2x2 obstacle block (corners).
    {
        GridMap truth = make_truth(S, S, sres);
        for (int r = 6; r <= 7; ++r) {
            for (int c = 6; c <= 7; ++c) set_occ(truth, r, c);
        }
        Simulator sim = Simulator::from_truth(truth, ssensor);
        const std::vector<std::pair<int, int>> cons_pos = {
            {6, 2}, {12, 2}, {18, 2}, {3, 3}, {12, 10}, {3, 14}};
        for (const auto& rc : cons_pos) {
            const auto [px, py] = cell_center(rc.first, rc.second, sres);
            KnownMap km(5.0, 5.0, sres, kInflate);
            sim.scan(px, py, km);
            g3_conf += km.conflicts();
            g3_cons_bad += sim.known_free_on_truth_obstacle(km) +
                           sim.known_occupied_on_truth_free(km);
        }
        const auto [px, py] = cell_center(6, 2, sres);
        KnownMap km(5.0, 5.0, sres, kInflate);
        sim.scan(px, py, km);
        for (int r = 6; r <= 7; ++r) {
            for (int c = 8; c < S; ++c) {
                if (km.state(r, c) != explore::UNKNOWN) ++behind_C;
            }
        }
        std::cout << "[G3-C corner block] sensor=(row 6,col 2) behind_block_known="
                  << behind_C << " (exp 0)\n";
    }
    g3_shadow_viol = behind_A + shadow_known_B + behind_C;

    // Random-ray oracle: DDA traversal vs. densified sampling (step = res/200)
    // on the synthetic maps and on real map seed 1 (origins = known-free cells).
    // Safety criterion: DDA must never hit LATER than the dense oracle (i.e. it
    // never misses an obstacle). A mismatch where DDA hits a thin sliver the
    // dense sampling stepped over is correct behaviour and is counted
    // separately as "dda_earlier".
    long oracle_total = 0, oracle_mismatch = 0, oracle_range_tol = 0, oracle_dda_earlier = 0;
    {
        GridMap truthA = make_truth(S, S, sres);
        for (int r = 0; r < S; ++r) set_occ(truthA, r, 12);
        GridMap truthB = make_truth(S, S, sres);
        for (int r = 0; r < S; ++r) {
            if (r != 12) set_occ(truthB, r, 12);
        }
        GridMap truthC = make_truth(S, S, sres);
        for (int r = 6; r <= 7; ++r) {
            for (int c = 6; c <= 7; ++c) set_occ(truthC, r, c);
        }

        struct Origin {
            const Simulator* sim;
            double x;
            double y;
        };
        std::vector<Simulator> syn_sims;
        syn_sims.reserve(3);
        syn_sims.push_back(Simulator::from_truth(truthA, ssensor));
        syn_sims.push_back(Simulator::from_truth(truthB, ssensor));
        syn_sims.push_back(Simulator::from_truth(truthC, ssensor));
        Simulator sim_real(1, 0.12, sensor);

        std::vector<Origin> origins;
        const std::vector<std::pair<int, int>> syn_pos[3] = {
            {{4, 4}, {12, 4}, {20, 4}, {6, 8}, {12, 8}},
            {{12, 4}, {4, 6}, {20, 6}, {12, 8}},
            {{6, 2}, {12, 2}, {18, 2}, {12, 10}}};
        for (size_t i = 0; i < 3; ++i) {
            for (const auto& rc : syn_pos[i]) {
                const auto [px, py] = cell_center(rc.first, rc.second, sres);
                origins.push_back({&syn_sims[i], px, py});
            }
        }
        for (const auto& p : seed1_positions) origins.push_back({&sim_real, p.first, p.second});

        std::mt19937_64 rng(20261228ULL);
        std::uniform_real_distribution<double> ang(0.0, 2.0 * kPi);
        const int rays_per_origin = 100;
        for (const Origin& o : origins) {
            const SensorConfig& sc = o.sim->sensor();
            for (int j = 0; j < rays_per_origin; ++j) {
                const double th = ang(rng);
                const auto dda = o.sim->first_obstacle_dda(o.x, o.y, th);
                const auto dense = o.sim->first_obstacle_dense(o.x, o.y, th);
                ++oracle_total;
                if (dda == dense) continue;
                const double inf = std::numeric_limits<double>::infinity();
                const double dx = std::cos(th), dy = std::sin(th);
                const double t_dda =
                    (dda.first >= 0) ? ray_cell_entry(o.x, o.y, dx, dy, dda.first, dda.second,
                                                      o.sim->resolution())
                                     : inf;
                const double t_dense =
                    (dense.first >= 0) ? ray_cell_entry(o.x, o.y, dx, dy, dense.first,
                                                        dense.second, o.sim->resolution())
                                       : inf;
                if (t_dda <= t_dense + 1e-9) {
                    // DDA hit no later: either a thin sliver the dense sampling
                    // stepped over (dense sampling is only an approximation) or a
                    // range-boundary tie. Correct behaviour.
                    ++oracle_dda_earlier;
                    continue;
                }
                // DDA hit LATER than the dense oracle -> suspicious. Tolerate only
                // when the dense hit sits at the very edge of the sensor range.
                bool boundary = false;
                if (dense.first >= 0) {
                    const double d = dist_point_to_cell(o.x, o.y, dense.first, dense.second,
                                                        o.sim->resolution());
                    boundary = d > sc.range - 0.005;
                }
                if (boundary) {
                    ++oracle_range_tol;
                } else {
                    ++oracle_mismatch;
                    if (oracle_mismatch <= 10) {
                        std::cout << "  [oracle mismatch] origin=(" << o.x << "," << o.y
                                  << ") theta=" << th << " dda=(" << dda.first << ","
                                  << dda.second << ") dense=(" << dense.first << ","
                                  << dense.second << ") t_dda=" << t_dda
                                  << " t_dense=" << t_dense << "\n";
                    }
                }
            }
        }
        std::cout << "[G3-D ray oracle] origins=" << origins.size() << " rays=" << oracle_total
                  << " dda_missed_obstacle=" << oracle_mismatch
                  << " dda_earlier_dense_sliver_or_tie=" << oracle_dda_earlier
                  << " range_boundary_tolerated=" << oracle_range_tol << " (exp 0 missed)\n";
    }

    // ---------- Summaries ----------
    const bool g1_pass = (g1_bad == 0);
    const bool g2_pass = (g2_bad == 0 && g_conf == 0);
    const bool g3_pass = (g3_cons_bad == 0 && g3_conf == 0 && g3_shadow_viol == 0 &&
                          behind_known_B > 0 && oracle_mismatch == 0);
    const bool g4_pass = (g4_beyond == 0);
    const bool plan_ok = (g_plan_bad == 0);

    std::cout << "\n----- E0 results -----\n";
    std::cout << "G1 known-free on truth obstacles : bad=" << g1_bad
              << " over " << n_scans << " scans / " << n_positions << " positions / 6 seeds ("
              << known_free_total << " known-free cells) => " << (g1_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G2 known-occupied subset of truth : occupied_not_truth=" << g2_bad
              << " conflicts=" << g_conf << " known_occ=" << known_occ_total << " => "
              << (g2_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G3 no wall penetration          : consistency_bad=" << g3_cons_bad
              << " conflicts=" << g3_conf << " shadow_known=" << g3_shadow_viol
              << " gap_behind_known=" << behind_known_B
              << " dda_missed_obstacle=" << oracle_mismatch
              << " dda_earlier=" << oracle_dda_earlier
              << " (of " << oracle_total << " rays) => " << (g3_pass ? "PASS" : "FAIL") << "\n";
    std::cout << "G4 range bound                  : known=" << g4_known
              << " beyond_range_known=" << g4_beyond << " far_cells=" << g4_far_cells
              << " far_unknown=" << g4_far_unknown << " => " << (g4_pass ? "PASS" : "FAIL")
              << "\n";
    std::cout << "extra plan semantics            : passable_not_free=" << g_plan_bad
              << " => " << (plan_ok ? "PASS" : "FAIL") << "\n";

    const int ngates = 4;
    const int npass = (g1_pass ? 1 : 0) + (g2_pass ? 1 : 0) + (g3_pass ? 1 : 0) + (g4_pass ? 1 : 0);
    std::cout << "\nE0 summary: " << npass << "/" << ngates << " gates PASS\n";

    std::ofstream csv(out_dir + "/e0_summary.csv");
    csv << "gate,name,pass,detail\n";
    csv << "G1,known_free_on_truth_obstacles," << (g1_pass ? 1 : 0) << ",\"bad=" << g1_bad
        << ";scans=" << n_scans << ";positions=" << n_positions << ";known_free="
        << known_free_total << "\"\n";
    csv << "G2,known_occupied_subset_of_truth," << (g2_pass ? 1 : 0)
        << ",\"occupied_not_truth=" << g2_bad << ";conflicts=" << g_conf
        << ";known_occ=" << known_occ_total << "\"\n";
    csv << "G3,no_wall_penetration," << (g3_pass ? 1 : 0)
        << ",\"consistency_bad=" << g3_cons_bad << ";conflicts=" << g3_conf
        << ";behind_wall_known=" << behind_A << ";deep_shadow_known=" << shadow_known_B
        << ";behind_block_known=" << behind_C << ";gap_behind_known=" << behind_known_B
        << ";dda_missed_obstacle=" << oracle_mismatch << ";dda_earlier=" << oracle_dda_earlier
        << ";oracle_total=" << oracle_total << "\"\n";
    csv << "G4,range_bound," << (g4_pass ? 1 : 0) << ",\"beyond_range_known=" << g4_beyond
        << ";far_cells=" << g4_far_cells << ";far_unknown=" << g4_far_unknown
        << ";known=" << g4_known << "\"\n";
    csv << "EXPLAN,planning_map_semantics," << (plan_ok ? 1 : 0)
        << ",\"passable_not_free=" << g_plan_bad << "\"\n";

    return (g1_pass && g2_pass && g3_pass && g4_pass) ? 0 : 1;
}
