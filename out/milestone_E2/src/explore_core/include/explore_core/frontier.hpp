// Frontier detection & clustering on the tri-state known map (task_spec 4.3).
//
// Own work (E1): independent of the hw1/hw2 code except astar/diagonal_ok.
//
// Definitions (all on the KnownMap; requires refresh_planning() after the
// latest observations):
//   * Frontier cell: state == FREE and at least one of its 8 IN-BOUNDS
//     neighbours is UNKNOWN. Out-of-bounds neighbours are not "unknown"
//     (otherwise map-border free cells would point off the map).
//   * Reachable: passable in the planning map (KnownMap::passable = FREE and
//     outside the 0.4 m inflation of known OCCUPIED cells) and connected to
//     the robot cell through passable cells with the SAME 8-connected +
//     diagonal_ok rule as astar(), so "reachable" implies an A* path exists.
//   * Cluster: 8-connected component of reachable frontier cells (equivalent
//     to scipy.ndimage.label with an 8-connectivity structure). Components
//     with fewer than min_size cells are dropped.
//   * Representative point: the cluster cell closest (Euclidean, cell centres)
//     to the cluster centroid; ties broken by row-major order. Every cluster
//     cell is passable & reachable, so the representative is too.
#pragma once

#include <cstdint>
#include <utility>
#include <vector>

#include "explore_core/known_map.hpp"

namespace explore {

struct FrontierCluster {
    int id = -1;                             // index in the returned vector
    std::vector<std::pair<int, int>> cells;  // (row, col), sorted row-major
    double centroid_x = 0.0;                 // world, meters
    double centroid_y = 0.0;
    std::pair<int, int> rep_cell{-1, -1};    // representative (row, col)
    double rep_x = 0.0;                      // world, meters
    double rep_y = 0.0;
    int size() const { return static_cast<int>(cells.size()); }
};

struct FrontierStats {
    int frontier_cells_total = 0;         // raw frontier cells (FREE + UNKNOWN 8-neighbour)
    int frontier_cells_unreachable = 0;   // raw frontier cells that are not reachable
    int clusters_before_size_filter = 0;  // 8-components of reachable frontier cells
    int dropped_small = 0;                // components with size < min_size
    int kept = 0;                         // clusters returned
};

// Raw frontier mask (row-major, rows*cols): 1 = FREE with an in-bounds UNKNOWN
// 8-neighbour. No reachability or size filtering.
std::vector<uint8_t> frontier_mask(const KnownMap& map);

// Reachability mask over passable cells from robot_rc (same connectivity as
// astar). Returns false if robot_rc is not passable (mask stays all zero).
bool reachable_mask(const KnownMap& map, std::pair<int, int> robot_rc,
                    std::vector<uint8_t>& out);

// Detect, cluster and filter frontier clusters (map.refresh_planning() must be
// current). stats may be null.
std::vector<FrontierCluster> detect_frontiers(const KnownMap& map,
                                              std::pair<int, int> robot_rc,
                                              int min_size = 3,
                                              FrontierStats* stats = nullptr);

// Information gain placeholder (task_spec 4.4): number of UNKNOWN cells whose
// centre lies within range_m (inclusive) of world point (x, y). Ignores
// occlusion.
long information_gain(const KnownMap& map, double x, double y, double range_m);

}  // namespace explore
