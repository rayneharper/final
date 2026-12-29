// Closed-loop exploration framework (E2: simple path follower on the plan map,
// actual state integrated by the controlled Plant from hw2).
//
// Own work (E2). Truth isolation: this module only talks to Simulator through
// scan() (observations) and aggregate evaluation methods (coverage counts,
// collision / clearance queries). The truth grid stays private to Simulator.
//
// Rolling structure (task_spec 3 / 4.8):
//   * Replan trigger: periodic every T_replan (default 0.5 s) + events:
//       - reached_goal : remaining path length <= reach_tol (arrived at target)
//       - target_lost  : previous target cluster is no longer a frontier candidate
//       - path_conflict: remaining path conflicts with the freshly updated map
//       - plan_failure : A* failed for the selected target (blacklisted, retry)
//     Because the sensor is updated in sync with the replan cycle (confirmed
//     2026-12-28), target_lost / path_conflict are detected right after the
//     scan at the replan instant; reached_goal triggers an immediate replan
//     between periodic ticks.
//   * Sensor: one full 360-degree scan at the current actual position at every
//     replan (t = 0 included -> initial free space from the first frame).
//   * Control: every dt_mpc the path follower computes u (acceleration command,
//     |u| <= u_max), then Plant::step(u, dt_mpc) integrates the actual state.
//     Replan computation is treated as instantaneous in simulation time; its
//     wall-clock time is recorded (task_spec 4.7 placeholder).
//   * Termination: coverage >= threshold, no reachable frontier, timeout,
//     stuck (>= max_consecutive_stuck stuck blacklists) or plan_failures.
#pragma once

#include <string>
#include <vector>

#include "explore_core/goal_selector.hpp"
#include "explore_core/known_map.hpp"
#include "explore_core/plant.hpp"
#include "explore_core/simulator.hpp"

namespace explore {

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
};

struct TriggerCounts {
    int periodic = 0;
    int reached_goal = 0;
    int target_lost = 0;
    int path_conflict = 0;
    int plan_failure = 0;
    int total() const {
        return periodic + reached_goal + target_lost + path_conflict + plan_failure;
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
};

// Run closed-loop exploration on `sim` (truth is private to Simulator).
// If log_csv_path is non-empty, writes a per-dt_mpc log CSV.
// If final_map is non-null, receives the final tri-state map.
ExploreRunResult run_exploration(Simulator& sim, const ExploreParams& params,
                                 const std::string& log_csv_path = "",
                                 KnownMap* final_map = nullptr);

}  // namespace explore
