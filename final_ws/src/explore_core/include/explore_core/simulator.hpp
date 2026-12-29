// Truth map + simulated 360-degree 2D lidar.
//
// Truth isolation: the raw truth occupancy grid is a PRIVATE member of
// Simulator. Planning-side modules only receive observations through scan();
// evaluation checks call aggregate methods that never hand out the grid.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "explore_core/grid_map.hpp"
#include "explore_core/known_map.hpp"

namespace explore {

struct SensorConfig {
    double range = 4.0;  // m
    int num_rays = 360;  // dtheta = 2*pi/360 = 0.01745 rad <= 0.5*res/range = 0.025 rad
};

struct SimMapInfo {
    int seed = 0;
    double target_density = 0.0;
    double actual_density = 0.0;
    int attempt = 0;
    int num_rects = 0;
};

// Coverage evaluation counts (task_spec 5); aggregate only, truth stays private.
struct CoverageCounts {
    long known_free = 0;        // map cells in state FREE (primary numerator)
    long denom_uninflated = 0;  // truth-free cells reachable from start, 8-conn, uninflated
    long known_free_aux = 0;    // known FREE cells inside the inflated-reachable set
    long denom_inflated = 0;    // truth-free cells reachable from start, obstacles inflated
};

class Simulator {
public:
    // Real map: generated exactly like hw1/hw2 (generate_valid_map; 20x10 m,
    // 0.2 m, start (1.5,1.5), inflation 0.4 m). The generator's end point
    // (18.5,8.5) is only a generator by-product and is NOT exposed here.
    explicit Simulator(int seed, double target_density,
                       const SensorConfig& sensor = SensorConfig());

    // Explicit truth grid (synthetic E0 scenarios / tests). Only the raw
    // obstacle layer is copied in; the truth is private afterwards.
    static Simulator from_truth(const GridMap& truth,
                                const SensorConfig& sensor = SensorConfig());

    const SensorConfig& sensor() const { return sensor_; }
    int rows() const { return rows_; }
    int cols() const { return cols_; }
    double resolution() const { return resolution_; }
    const SimMapInfo& map_info() const { return info_; }

    // One full 360-degree scan from world point (x, y), updating `map` in place.
    // Marks all cells traversed before the first obstacle as FREE, the first
    // obstacle cell as OCCUPIED, and stops there. Cells beyond range/map stay
    // unchanged.
    void scan(double x, double y, KnownMap& map) const;

    // --- Evaluation / verification helpers (aggregate; truth stays private) ---
    long known_free_on_truth_obstacle(const KnownMap& map) const;
    long known_occupied_on_truth_free(const KnownMap& map) const;
    long truth_occupied_count() const;

    // Coverage evaluation (task_spec section 5).
    //   primary: known_free / denom_uninflated
    //   auxiliary: known_free_aux / denom_inflated
    // denom_uninflated = truth-free cells reachable from the start cell via
    // plain 8-connectivity through uninflated truth-free cells.
    // denom_inflated = truth-free cells reachable from the start cell when
    // truth obstacles are dilated by map.inflate_cells().
    CoverageCounts coverage_counts(const KnownMap& map, double start_x, double start_y) const;

    // Collision / clearance evaluation for an actual trajectory point.
    // truth_occupied_at: cell lookup (uninflated); out of bounds counts as occupied.
    bool truth_occupied_at(double x, double y) const;
    // Minimum Euclidean distance from (x, y) to the nearest truth obstacle cell
    // rectangle [m]; +infinity if the truth map has no obstacles.
    double min_distance_to_truth_obstacle(double x, double y) const;

    // E3 evaluation only (aggregate; truth stays private): count a set of
    // sampled trajectory points that fall in truth-occupied cells and return
    // the minimum distance to truth obstacles over those points.
    struct TrajTruthStats {
        long collision_samples = 0;
        double min_clearance = std::numeric_limits<double>::infinity();
    };
    TrajTruthStats trajectory_truth_stats(
        const std::vector<std::pair<double, double>>& points) const;

    // E5 plotting helper (evaluation only; the truth grid itself stays
    // private): boundary edges of the truth obstacles as world-coordinate
    // segments {x1, y1, x2, y2} (edges between a truth-occupied cell and a
    // non-occupied neighbour or the map border). Used only to draw the truth
    // obstacle outline in E5 snapshot figures; never used by the planner.
    std::vector<std::array<double, 4>> truth_obstacle_outline() const;

    // --- Ray probes for E0 gate 3 (return only what a ray observes) ---
    // First obstacle cell hit by a ray, or {-1,-1} if none within range/map.
    std::pair<int, int> first_obstacle_dda(double x, double y, double theta) const;
    std::pair<int, int> first_obstacle_dense(double x, double y, double theta) const;

private:
    Simulator() = default;

    bool in_bounds(int row, int col) const {
        return row >= 0 && row < rows_ && col >= 0 && col < cols_;
    }
    bool truth_occupied(int row, int col) const;
    std::size_t idx(int row, int col) const {
        return static_cast<std::size_t>(row) * static_cast<std::size_t>(cols_) +
               static_cast<std::size_t>(col);
    }

    // Amanatides-Woo grid traversal with conservative corner handling.
    std::pair<int, int> traverse_dda(double x, double y, double theta, KnownMap* map) const;
    // Densified reference traversal (step = res/200) for oracle comparisons.
    std::pair<int, int> traverse_dense(double x, double y, double theta, KnownMap* map) const;

    int rows_ = 0;
    int cols_ = 0;
    double resolution_ = 0.2;
    std::vector<int8_t> truth_occ_;  // PRIVATE: 1 = truth obstacle (raw, un-inflated)
    SensorConfig sensor_;
    SimMapInfo info_;
};

}  // namespace explore
