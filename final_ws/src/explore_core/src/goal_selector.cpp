// Own work (E1): target selection, hysteresis and stuck/blacklist logic.
#include "explore_core/goal_selector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "explore_core/astar.hpp"
#include "explore_core/frontier.hpp"

namespace explore {
namespace {

// Cells are row-major sorted (r, c); two-pointer intersection test.
bool cells_overlap(const std::vector<std::pair<int, int>>& a,
                   const std::vector<std::pair<int, int>>& b) {
    size_t i = 0, j = 0;
    while (i < a.size() && j < b.size()) {
        if (a[i] == b[j]) return true;
        if (a[i] < b[j]) {
            ++i;
        } else {
            ++j;
        }
    }
    return false;
}

// argmin J; ties -> smaller L; ties -> smaller cluster id (row-major order).
int argmin_candidate(const std::vector<GoalCandidate>& cands) {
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

GoalSelector::GoalSelector(const GoalSelectorParams& params) : params_(params) {}

void GoalSelector::clear_target() { has_target_ = false; }

void GoalSelector::reset() {
    has_target_ = false;
    had_target_history_ = false;
    current_ = GoalCandidate();
    t_last_progress_ = 0.0;
    d_min_ = 0.0;
    switch_count_ = 0;
    blacklist_.clear();
    blacklist_history_.clear();
    fail_counts_.clear();
    unplannable_.clear();
}

void GoalSelector::prune_blacklist(double now) {
    blacklist_.erase(std::remove_if(blacklist_.begin(), blacklist_.end(),
                                    [now](const BlacklistEntry& e) { return e.expires <= now; }),
                     blacklist_.end());
}

void GoalSelector::record_blacklist_event(const FrontierCluster& cl, double now,
                                          const std::string& reason, double expires) {
    BlacklistEvent ev;
    ev.time = now;
    ev.reason = reason;
    ev.rep_cell = cl.rep_cell;
    ev.x = cl.rep_x;
    ev.y = cl.rep_y;
    ev.cluster_size = cl.size();
    ev.expires = expires;
    blacklist_history_.push_back(ev);
}

void GoalSelector::blacklist_cluster(const FrontierCluster& cl, double now,
                                     const std::string& reason) {
    BlacklistEntry e;
    e.cells = cl.cells;
    e.expires = now + params_.blacklist_duration;
    blacklist_.push_back(e);
    record_blacklist_event(cl, now, reason, e.expires);
}

void GoalSelector::normalize(std::vector<GoalCandidate>& cands) const {
    double lmax = 0.0, gmax = 0.0;
    for (const auto& c : cands) {
        lmax = std::max(lmax, c.L);
        gmax = std::max(gmax, static_cast<double>(c.G));
    }
    for (auto& c : cands) {
        c.L_norm = (lmax > 0.0) ? c.L / lmax : 0.0;
        c.G_norm = (gmax > 0.0) ? static_cast<double>(c.G) / gmax : 0.0;
        c.J = c.L_norm - params_.lambda * c.G_norm;
        c.J_shift = c.J + params_.lambda;
    }
}

void GoalSelector::report_plan_failure(double now) {
    if (!has_target_) return;
    const FrontierCluster& cl = current_.cluster;
    if (params_.max_plan_failures_per_frontier <= 0) {
        // E1/E2 behaviour: temporary blacklist only.
        blacklist_cluster(cl, now, "plan_fail");
        has_target_ = false;
        return;
    }
    // E3: persistent per-frontier failure budget (matched by cell overlap).
    int fi = -1;
    for (int i = 0; i < static_cast<int>(fail_counts_.size()); ++i) {
        if (cells_overlap(fail_counts_[static_cast<size_t>(i)].cells, cl.cells)) {
            fi = i;
            break;
        }
    }
    if (fi < 0) {
        fail_counts_.push_back(FailEntry());
        fi = static_cast<int>(fail_counts_.size()) - 1;
    }
    fail_counts_[static_cast<size_t>(fi)].cells = cl.cells;  // latest cluster shape
    ++fail_counts_[static_cast<size_t>(fi)].count;
    if (fail_counts_[static_cast<size_t>(fi)].count >= params_.max_plan_failures_per_frontier) {
        // Budget exhausted: permanently unplannable for the rest of the run.
        unplannable_.push_back(cl.cells);
        record_blacklist_event(cl, now, "unplannable",
                               std::numeric_limits<double>::infinity());
    } else {
        blacklist_cluster(cl, now, "plan_fail");
    }
    has_target_ = false;
}

SelectionResult GoalSelector::select(const KnownMap& map, std::pair<int, int> robot_rc,
                                     double now, double sensor_range) {
    SelectionResult res;
    prune_blacklist(now);

    const int rows = map.rows();
    const int cols = map.cols();
    auto cell_idx = [cols](int r, int c) {
        return static_cast<size_t>(r) * static_cast<size_t>(cols) + static_cast<size_t>(c);
    };
    std::vector<uint8_t> bl_cell(static_cast<size_t>(rows) * static_cast<size_t>(cols), 0);
    for (const auto& e : blacklist_) {
        for (const auto& rc : e.cells) bl_cell[cell_idx(rc.first, rc.second)] = 1;
    }
    std::vector<uint8_t> unpl_cell(static_cast<size_t>(rows) * static_cast<size_t>(cols), 0);
    for (const auto& cells : unplannable_) {
        for (const auto& rc : cells) unpl_cell[cell_idx(rc.first, rc.second)] = 1;
    }

    // Evaluate candidate clusters.
    const std::vector<FrontierCluster> clusters =
        detect_frontiers(map, robot_rc, params_.min_frontier_size);
    const GridMap& pg = map.plan_grid_map();
    for (const auto& cl : clusters) {
        // Unplannable check before the temporary blacklist (a frontier that has
        // exhausted its failure budget stays unplannable for the whole run).
        bool unpl = false;
        for (const auto& rc : cl.cells) {
            if (unpl_cell[cell_idx(rc.first, rc.second)]) {
                unpl = true;
                break;
            }
        }
        if (unpl) {
            ++res.unplannable_skipped;
            continue;
        }
        bool blocked = false;
        for (const auto& rc : cl.cells) {
            if (bl_cell[cell_idx(rc.first, rc.second)]) {
                blocked = true;
                break;
            }
        }
        if (blocked) {
            ++res.blacklisted_skipped;
            continue;
        }
        const AstarResult ar = astar(pg, robot_rc, cl.rep_cell);
        if (!ar.found) continue;  // unreachable after map update: drop
        GoalCandidate cand;
        cand.cluster = cl;
        cand.L = ar.length * map.resolution();
        cand.G = information_gain(map, cl.rep_x, cl.rep_y, sensor_range);
        res.candidates.push_back(cand);
    }
    normalize(res.candidates);

    // Stuck check on the previous target (before choosing).
    if (has_target_) {
        int mi = -1;
        for (size_t i = 0; i < res.candidates.size(); ++i) {
            if (cells_overlap(res.candidates[i].cluster.cells, current_.cluster.cells)) {
                mi = static_cast<int>(i);
                break;
            }
        }
        if (mi < 0) {
            res.target_lost = true;
            has_target_ = false;
        } else {
            const double l_cur = res.candidates[static_cast<size_t>(mi)].L;
            if (l_cur < d_min_ - params_.progress_eps) {
                d_min_ = l_cur;
                t_last_progress_ = now;
            }
            if (now - t_last_progress_ >= params_.t_stuck - 1e-9) {
                blacklist_cluster(res.candidates[static_cast<size_t>(mi)].cluster, now, "stuck");
                res.blacklisted_event = true;
                res.candidates.erase(res.candidates.begin() + mi);
                normalize(res.candidates);
                has_target_ = false;
            }
        }
    }

    if (res.candidates.empty()) {
        res.has_target = false;
        if (res.target_lost) {
            res.reason = "target_lost_no_candidates";
        } else if (res.blacklisted_event) {
            res.reason = "blacklisted_no_candidates";
        } else if (res.unplannable_skipped > 0) {
            res.reason = "unplannable_no_candidates";
        } else {
            res.reason = "no_candidates";
        }
        return res;
    }

    const int best = argmin_candidate(res.candidates);

    if (!has_target_) {
        // Fresh selection: initial acquisition, after target loss, or after a
        // blacklist. Re-acquisition after loss/blacklist counts as a switch.
        current_ = res.candidates[static_cast<size_t>(best)];
        has_target_ = true;
        t_last_progress_ = now;
        d_min_ = current_.L;
        res.has_target = true;
        res.target = current_;
        if (had_target_history_) {
            res.switched = true;
            ++switch_count_;
        } else {
            res.first_acquisition = true;
        }
        had_target_history_ = true;
        if (res.target_lost) {
            res.reason = "reselect_after_lost";
        } else if (res.blacklisted_event || res.blacklisted_skipped > 0) {
            res.reason = "reselect_after_blacklist";
        } else {
            res.reason = "initial";
        }
        return res;
    }

    // Current target still valid: find its matched candidate.
    int cur_idx = -1;
    for (size_t i = 0; i < res.candidates.size(); ++i) {
        if (cells_overlap(res.candidates[i].cluster.cells, current_.cluster.cells)) {
            cur_idx = static_cast<int>(i);
            break;
        }
    }
    if (cur_idx == best) {
        current_ = res.candidates[static_cast<size_t>(cur_idx)];  // refresh cells/rep
        res.reason = "keep_current";
    } else {
        const double cur_jp = res.candidates[static_cast<size_t>(cur_idx)].J_shift;
        const double best_jp = res.candidates[static_cast<size_t>(best)].J_shift;
        if (best_jp < (1.0 - params_.hysteresis) * cur_jp - 1e-12) {
            current_ = res.candidates[static_cast<size_t>(best)];
            t_last_progress_ = now;
            d_min_ = current_.L;
            ++switch_count_;
            res.switched = true;
            res.reason = "switch_better";
        } else {
            current_ = res.candidates[static_cast<size_t>(cur_idx)];
            res.reason = "keep_hysteresis";
        }
    }
    res.has_target = true;
    res.target = current_;
    return res;
}

}  // namespace explore
