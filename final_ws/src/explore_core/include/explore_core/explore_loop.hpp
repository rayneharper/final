// Closed-loop exploration framework (E2: simple path follower; E3: MINCO local
// trajectory + MPC tracking). Actual state is always integrated by the Plant.
//
// Own work (E2/E3). Truth isolation: this module only talks to Simulator
// through scan() (observations) and aggregate evaluation methods (coverage
// counts, collision / clearance queries, trajectory truth stats). The truth
// grid stays private to Simulator.
//
// Rolling structure (task_spec 3 / 4.8):
//   * Replan trigger: periodic every T_replan (default 0.5 s) + events:
//       - reached_goal : remaining global path length <= reach_tol (arrived)
//       - target_lost  : previous target cluster is no longer a frontier candidate
//       - path_conflict: remaining path / local trajectory conflicts with map
//       - plan_failure : A* or MINCO (after retries) failed -> blacklist, retry
//       - traj_end     : (E3 only) elapsed time reached the local trajectory end
//     Because the sensor is updated in sync with the replan cycle (confirmed
//     2026-12-28), target_lost / path_conflict are detected right after the
//     scan at the replan instant; reached_goal / traj_end trigger an immediate
//     replan between periodic ticks.
//   * Sensor: one full 360-degree scan at the current actual position at every
//     replan (t = 0 included -> initial free space from the first frame).
//   * Control: every dt_mpc either
//       - simple follower (E2): velocity-tracking follower on the A* polyline;
//       - MINCO + MPC (E3): local MINCO trajectory (start = actual p, v, a;
//         end v = a = 0) built from the global path prefix of length
//         L_horizon, checked densely; MPC tracks the reference sampled at
//         actual elapsed time and only the first control is applied.
//     Then Plant::step(u, dt_mpc) integrates the actual state. Replan
//     computation is treated as instantaneous in simulation time; its
//     wall-clock time is recorded (task_spec 4.7 placeholder).
//   * Termination: coverage >= threshold, no reachable frontier, timeout,
//     stuck (>= max_consecutive_stuck stuck blacklists) or plan_failures.
#pragma once

#include <string>
#include <vector>

#include "explore_core/goal_selector.hpp"
#include "explore_core/known_map.hpp"
#include "explore_core/minco_s3.hpp"
#include "explore_core/mpc.hpp"
#include "explore_core/optimizer.hpp"
#include "explore_core/plant.hpp"
#include "explore_core/simulator.hpp"

namespace explore {

enum class ControllerType {
    SimpleFollower,  // E2
    MincoMpc,        // E3
};

// E3 parameters (confirmed 2026-12-28): L_horizon 3.0 m (<= R_sense - 1.0 m),
// endpoint v = a = 0, v_max 2.0 m/s, a_max 5.0 m/s^2, MPC u_max 5.0 m/s^2,
// post-check dt 0.01 s with +5% tolerance, obstacle weight x10 retries (max 3).
struct MincoMpcParams {
    // local trajectory horizon
    double l_horizon = 3.0;           // m, arc length along global A* path
    double endpoint_clearance = 0.4;  // m, pull endpoint back until plan clearance >= this
    double min_horizon = 0.3;         // m, shorter remaining path -> skip local traj (hover)
    // MINCO cost weights (hw2 defaults; d_safe = inflation radius 0.4 m)
    double w_energy = 1.0;
    double w_time = 1.0;
    double w_obstacle = 1e3;
    double w_velocity = 100.0;
    double w_acceleration = 10.0;
    double d_safe = 0.4;
    double v_max = 2.0;  // m/s (soft penalty + post-check)
    double a_max = 5.0;  // m/s^2 (soft penalty + post-check)
    int samples_per_piece = 16;
    // MINCO optimizer options (hw2 defaults: piece_num 12, v_ref 1.0, T_min 0.4)
    OptOptions opt;
    // post-check
    double check_dt = 0.01;     // s
    double check_v_tol = 1.05;  // +5% numerical tolerance
    double check_a_tol = 1.05;
    int max_obstacle_retries = 3;  // re-solve with obstacle weight x factor
    double obstacle_retry_factor = 10.0;
    // E3 failure handling (confirmed 2026-12-29): a frontier that fails planning
    // (A* or MINCO after retries) this many times is marked permanently
    // unplannable and skipped; when only unplannable frontiers remain the run
    // ends with outcome "plan_failures" (not "no_frontier").
    int plan_fail_budget = 3;
    // MPC (hw2 defaults, u_max overridden to 5.0 as confirmed)
    MpcParams mpc;
    MincoMpcParams() { mpc.u_max = 5.0; }
};

struct ExploreParams {
    // world / map (same as hw1)
    double width = 20.0;
    double height = 10.0;
    double resolution = 0.2;
    double inflate_radius = 0.4;
    double start_x = 1.5;
    double start_y = 1.5;
    // timing (confirmed 2026-12-28: dt_mpc from hw2, T_replan = 0.5 s)
    double dt_mpc = 0.05;
    double t_replan = 0.5;
    double min_replan_gap = 0.1;  // min sim-time between arrival-triggered replans
    // termination (confirmed 2026-12-28)
    double coverage_threshold = 0.95;
    double timeout = 300.0;
    // simple path follower (E2; limits follow hw2 v_max / a_max)
    double v_max = 2.0;      // m/s
    double u_max = 5.0;      // m/s^2 acceleration command box
    double k_v = 8.0;        // velocity tracking gain [1/s]
    double k_ct = 2.0;       // cross-track correction gain [1/s]
    double a_dec = 1.2;      // planned deceleration for the stop profile [m/s^2]
    double stop_margin = 0.5;  // aim to stop this far before the path end [m]
    double reach_tol = 0.65;   // arrival when remaining path length <= this [m]
    double k_clear = 2.0;      // speed governor: v_cap = k_clear * plan clearance [1/s]
    double clearance_range = 1.0;  // clearance query cap [m]
    // failure handling
    int max_consecutive_stuck = 5;
    int max_consecutive_plan_fail = 5;
    // modules
    GoalSelectorParams selector;
    PlantParams plant;
    // controller (E2 default unchanged: simple follower)
    ControllerType controller = ControllerType::SimpleFollower;
    MincoMpcParams minco_mpc;
};

struct TriggerCounts {
    int periodic = 0;
    int reached_goal = 0;
    int target_lost = 0;
    int path_conflict = 0;
    int plan_failure = 0;
    int traj_end = 0;  // E3 only: local trajectory end reached
    int total() const {
        return periodic + reached_goal + target_lost + path_conflict + plan_failure + traj_end;
    }
};

struct TrackPoint {
    double t = 0.0;
    double x = 0.0, y = 0.0;
    double vx = 0.0, vy = 0.0;
    double coverage = 0.0;
};

struct ExploreRunResult {
    std::string outcome;  // no_frontier / coverage_threshold / timeout / stuck / plan_failures
    bool success = false;  // (no_frontier or coverage_threshold) and collisions == 0
    bool coverage_threshold_reached = false;
    double t_coverage_threshold = -1.0;  // simulation time [s]; < 0 if not reached
    double end_time = 0.0;
    double coverage = 0.0;      // primary: known_free / denom_uninflated
    double coverage_aux = 0.0;  // auxiliary: known_free_aux / denom_inflated
    long known_free = 0, known_free_aux = 0, denom_uninflated = 0, denom_inflated = 0;
    double flight_distance = 0.0;
    long collisions = 0;
    double min_clearance = 0.0;  // to truth obstacles; +inf if none (reported as -1)
    int replans = 0;
    TriggerCounts triggers;
    double replan_ms_mean = 0.0, replan_ms_max = 0.0;
    int target_switches = 0;
    int blacklist_count = 0;
    int plan_failure_events = 0;
    int stuck_blacklist_events = 0;
    double max_speed = 0.0;
    std::vector<TrackPoint> track;
    // ---- E3 (MINCO + MPC) statistics; zero / -1 in simple-follower mode ----
    int traj_plans = 0;             // accepted local trajectories
    int traj_short_skips = 0;       // remaining path < min_horizon -> no local traj
    int minco_opt_calls = 0;        // optimize_minco() calls (incl. retries)
    int minco_opt_failures = 0;     // optimize_minco() returned success=false
    int nonconverged_accepted = 0;  // accepted trajectories whose optimizer ret < 0
                                    // (accepted because the 0.01 s post-check passed)
    int traj_check_failures = 0;    // post-check failures (before retry)
    int check_fail_collision = 0;   // failures whose cause included a collision sample
    int check_fail_velocity = 0;    // failures exceeding v_max * v_tol
    int check_fail_accel = 0;       // failures exceeding a_max * a_tol
    int check_fail_max_coll_samples = 0;
    double check_fail_max_v = 0.0, check_fail_max_a = 0.0;
    int minco_retries = 0;          // extra solves with obstacle weight x10
    double minco_ms_mean = 0.0, minco_ms_max = 0.0;  // wall clock per optimize call
    int mpc_solves = 0;
    double mpc_ms_mean = 0.0, mpc_ms_max = 0.0;
    double traj_vmax = 0.0, traj_amax = 0.0;      // over accepted trajectories
    long traj_planmap_collision_samples = 0;      // over accepted trajectories (must be 0)
    long traj_truth_collision_samples = 0;        // EVALUATION ONLY (truth stats)
    double traj_min_truth_clearance = -1.0;       // EVALUATION ONLY; -1 if none
    double track_err_rmse = 0.0, track_err_max = 0.0;  // actual vs reference at t_rel
};

// Run closed-loop exploration on `sim` (truth is private to Simulator).
// If log_csv_path is non-empty, writes a per-dt_mpc log CSV.
// If final_map is non-null, receives the final tri-state map.
ExploreRunResult run_exploration(Simulator& sim, const ExploreParams& params,
                                 const std::string& log_csv_path = "",
                                 KnownMap* final_map = nullptr);

}  // namespace explore
