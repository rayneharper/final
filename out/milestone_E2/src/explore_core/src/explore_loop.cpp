// Own work (E2): rolling closed-loop exploration with a simple path follower.
#include "explore_core/explore_loop.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "explore_core/astar.hpp"
#include "explore_core/frontier.hpp"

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

}  // namespace

ExploreRunResult run_exploration(Simulator& sim, const ExploreParams& P,
                                 const std::string& log_csv_path, KnownMap* final_map) {
    ExploreRunResult res;
    res.min_clearance = std::numeric_limits<double>::infinity();

    KnownMap km(P.width, P.height, P.resolution, P.inflate_radius);
    GoalSelector selector(P.selector);

    Plant plant;
    plant.set_params(P.plant);
    plant.init(P.start_x, P.start_y);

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
               "replan,trigger,replan_ms,truth_collision,clearance,s_rem\n";
        log << std::fixed << std::setprecision(9);
    }
    auto log_row = [&](double t, const Eigen::Vector2d& p, const Eigen::Vector2d& v,
                       const Eigen::Vector2d& u, double coverage, double coverage_aux,
                       int target_cluster, double target_L, int replan_flag,
                       const std::string& trigger, double replan_ms, bool collision,
                       double clearance, double s_rem) {
        if (!log.is_open()) return;
        const double clr = std::isfinite(clearance) ? clearance : -1.0;
        log << t << "," << p.x() << "," << p.y() << "," << v.x() << "," << v.y() << "," << u.x()
            << "," << u.y() << "," << v.norm() << "," << coverage << "," << coverage_aux << ","
            << target_cluster << "," << target_L << "," << replan_flag << "," << trigger << ","
            << replan_ms << "," << (collision ? 1 : 0) << "," << clr << "," << s_rem << "\n";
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
    int consecutive_plan_fail = 0;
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

    auto do_replan = [&](double t, const std::string& cause) -> std::string {
        const auto w0 = std::chrono::steady_clock::now();
        const Eigen::Vector2d p = plant.position();
        const auto robot_rc = km.world_to_grid(p.x(), p.y());

        // Sensor update in sync with the replan cycle.
        sim.scan(p.x(), p.y(), km);
        km.refresh_planning();
        update_coverage();
        if (!cov_threshold_reached && cov >= P.coverage_threshold - 1e-12) {
            cov_threshold_reached = true;
            t_cov_threshold = t;
        }

        // Event 1: does the remaining old path conflict with the fresh map?
        bool conflict = false;
        if (have_path) {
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
                        const bool same_rep = (sel.target.cluster.rep_cell == target_rep_cell);
                        arrived_latch = (cause == "reached_goal") && same_rep;
                        target_rep_cell = sel.target.cluster.rep_cell;
                        target_cluster = sel.target.cluster.id;
                        target_L = sel.target.L;
                        have_path = true;
                        consecutive_plan_fail = 0;
                        break;
                    }
                    // A* failed for this reachable target: blacklist it and retry.
                    selector.report_plan_failure(t);
                    ++plan_failed_this;
                    ++res.plan_failure_events;
                    ++consecutive_plan_fail;
                    continue;
                }
                // No target.
                have_path = false;
                target_cluster = -1;
                target_L = 0.0;
                arrived_latch = false;
                if (sel.candidates.empty() && !sel.blacklisted_event &&
                    sel.blacklisted_skipped == 0) {
                    outcome_here = "no_frontier";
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
            if (consecutive_plan_fail >= P.max_consecutive_plan_fail) {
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
        }

        std::string outcome_now;
        if (!cause.empty()) {
            outcome_now = do_replan(t, cause);
            t_last_replan = t;
            if (have_path) proj = project_path(path, p);  // new path at the current position
        }

        Eigen::Vector2d v_des = Eigen::Vector2d::Zero();
        double s_rem_log = 0.0;
        if (have_path) {
            s_rem_log = proj.s_rem;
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
        Eigen::Vector2d u = P.k_v * (v_des - v) + P.plant.k_drag * v;
        const double un = u.norm();
        if (un > P.u_max) u *= P.u_max / un;

        log_row(t, p, v, u, cov, cov_aux, target_cluster, target_L, replan_flag_step, trigger_step,
                replan_ms_step, hit, clr, s_rem_log);
        res.track.push_back({t, p.x(), p.y(), v.x(), v.y(), cov});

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
                    "", 0.0, hite, clre, 0.0);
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
    if (final_map) *final_map = km;
    return res;
}

}  // namespace explore
