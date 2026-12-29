// Frontier target selection (task_spec 4.4), own work (E1).
//
// Objective (confirmed 2026-12-28): per-decision max normalization over the
// candidate clusters
//     L~_k = L_k / max_j L_j      (A* path length [m], planning map)
//     G~_k = G_k / max_j G_j      (UNKNOWN cells within R_sense of rep)
//     J_k  = L~_k - lambda * G~_k
// lambda is dimensionless (default 0.5). lambda = 0 reduces EXACTLY to the
// nearest-frontier baseline (argmin J = argmin L, same tie-breaks).
//
// Hysteresis (default 20%): J may be negative, so the percentage is evaluated
// on the shifted non-negative cost J' = J + lambda in [0, 1 + lambda] (same
// ordering). While the current target is still a valid candidate cluster, the
// target is switched only if  J'_{new} < (1 - h) * J'_{cur}.
//
// Stuck / blacklist (default T_stuck = 10 s, temporary blacklist 30 s):
// the target distance L is tracked from the moment a target becomes current
// (and reset whenever d_min improves by more than progress_eps). If the target
// distance makes no progress for T_stuck seconds, the target's cluster cells
// are blacklisted for blacklist_duration seconds (temporary, because unknown
// cells turning FREE can make a previously unreachable frontier reachable),
// the event (time, reason, position, cluster size, expiry) is recorded, and a
// new target is chosen. Planning failures reported via report_plan_failure()
// blacklist the current target the same way (reason "plan_fail").
//
// Target tracking across map updates: the previous target's cell set is
// matched to a new candidate cluster by cell overlap (> 0); clusters are
// disjoint so at most one candidate can match. No overlap -> target lost.
#pragma once

#include <string>
#include <utility>
#include <vector>

#include "explore_core/frontier.hpp"
#include "explore_core/known_map.hpp"

namespace explore {

struct GoalSelectorParams {
    double lambda = 0.5;               // weight on normalized information gain
    double hysteresis = 0.2;           // switch if J'_new < (1-h) * J'_cur
    double t_stuck = 10.0;             // s without target-distance progress
    double blacklist_duration = 30.0;  // s; temporary blacklist
    int min_frontier_size = 3;         // cells; frontier cluster size filter
    double progress_eps = 1e-6;        // m; L decrease must exceed this to count
    // E3 (confirmed 2026-12-29): per-frontier plan-failure budget. report_plan_failure
    // counts failures per frontier (matched by cell overlap, persistent); once a
    // frontier reaches this budget it is marked permanently unplannable and skipped
    // by select() (instead of only the 30 s temporary blacklist). 0 = disabled
    // (E1/E2 behaviour: temporary blacklist only).
    int max_plan_failures_per_frontier = 0;
};

struct GoalCandidate {
    FrontierCluster cluster;
    double L = 0.0;        // A* path length from robot cell to rep [m]
    long G = 0;            // UNKNOWN cells in R_sense circle around rep
    double L_norm = 0.0;   // L / max L over candidates
    double G_norm = 0.0;   // G / max G over candidates
    double J = 0.0;        // L_norm - lambda * G_norm
    double J_shift = 0.0;  // J + lambda  (>= 0, same ordering as J)
};

struct BlacklistEvent {
    double time = 0.0;
    std::string reason;  // "stuck" or "plan_fail"
    std::pair<int, int> rep_cell{-1, -1};
    double x = 0.0;  // world position of the blacklisted target rep [m]
    double y = 0.0;
    int cluster_size = 0;
    double expires = 0.0;
};

struct SelectionResult {
    bool has_target = false;
    GoalCandidate target;                   // valid iff has_target
    std::vector<GoalCandidate> candidates;  // evaluated, post-blacklist, normalized
    bool switched = false;          // chosen target differs from previous target
    bool first_acquisition = false; // very first target of this selector
    bool target_lost = false;       // previous target no longer a frontier candidate
    bool blacklisted_event = false; // a target was blacklisted in this call (stuck)
    int blacklisted_skipped = 0;    // clusters filtered by the active blacklist
    int unplannable_skipped = 0;    // clusters skipped as permanently unplannable (E3)
    std::string reason;             // initial / keep_current / keep_hysteresis /
                                    // switch_better / reselect_after_lost /
                                    // reselect_after_blacklist / no_candidates /
                                    // target_lost_no_candidates / blacklisted_no_candidates /
                                    // unplannable_no_candidates
};

class GoalSelector {
public:
    explicit GoalSelector(const GoalSelectorParams& params = GoalSelectorParams());

    const GoalSelectorParams& params() const { return params_; }

    // Run one selection step. map must have refresh_planning() up to date;
    // robot_rc is the robot's current cell; now is simulation time [s];
    // sensor_range is R_sense for the information-gain placeholder.
    SelectionResult select(const KnownMap& map, std::pair<int, int> robot_rc,
                           double now, double sensor_range);

    // Caller reports that planning/optimization for the current target failed:
    // the target is blacklisted temporarily (reason "plan_fail") and cleared.
    void report_plan_failure(double now);

    bool has_target() const { return has_target_; }
    const GoalCandidate& target() const { return current_; }
    void clear_target();

    int switch_count() const { return switch_count_; }
    int blacklist_count() const { return static_cast<int>(blacklist_history_.size()); }
    const std::vector<BlacklistEvent>& blacklist_history() const { return blacklist_history_; }
    int active_blacklist_entries() const { return static_cast<int>(blacklist_.size()); }

    // Clear target, progress tracking, blacklist and counters (fresh run).
    void reset();

private:
    struct BlacklistEntry {
        std::vector<std::pair<int, int>> cells;
        double expires = 0.0;
    };
    struct FailEntry {
        std::vector<std::pair<int, int>> cells;
        int count = 0;
    };

    void blacklist_cluster(const FrontierCluster& cl, double now, const std::string& reason);
    void record_blacklist_event(const FrontierCluster& cl, double now, const std::string& reason,
                                double expires);
    void prune_blacklist(double now);
    void normalize(std::vector<GoalCandidate>& cands) const;

    GoalSelectorParams params_;
    bool has_target_ = false;
    bool had_target_history_ = false;  // a target was assigned at least once
    GoalCandidate current_;
    double t_last_progress_ = 0.0;
    double d_min_ = 0.0;
    int switch_count_ = 0;
    std::vector<BlacklistEntry> blacklist_;
    std::vector<BlacklistEvent> blacklist_history_;
    // E3 per-frontier failure budget (persistent within the run).
    std::vector<FailEntry> fail_counts_;
    std::vector<std::vector<std::pair<int, int>>> unplannable_;
};

}  // namespace explore
