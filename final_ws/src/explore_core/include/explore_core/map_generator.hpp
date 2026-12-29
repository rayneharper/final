// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/include/hw2_core/map_generator.hpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.
// Ported from hw1/hw1.py:
//   generate_forest_map (107-147), segment_blocked (150-158),
//   generate_valid_map (161-192).
#pragma once

#include <utility>
#include <vector>

#include "explore_core/grid_map.hpp"

namespace explore {

struct MapInfo {
    int seed = 0;
    int attempt = 0;
    int tries = 0;
    double target_density = 0.0;
    double actual_density = 0.0;
    int num_rects = 0;
    double path_length = 0.0;  // meters
    double detour = 0.0;
    std::vector<std::pair<int, int>> path;
};

// Builds the random rectangle "forest". Applies inflation at the end.
GridMap generate_forest_map(double width, double height, double resolution, int seed,
                            double start_x, double start_y, double end_x, double end_y,
                            double target_density = 0.08, double min_side = 0.6,
                            double max_side = 1.8, double min_gap = 1.6,
                            double clear_radius = 2.0, double inflate_radius = 0.4,
                            int max_tries = 8000, int* tries_out = nullptr);

bool segment_blocked(const GridMap& gm, double px, double py, double qx, double qy);

// Retries forest maps until: start/end free, straight line blocked (optional),
// A* path exists, detour >= min_detour. Throws on failure.
GridMap generate_valid_map(double width, double height, double resolution, int seed,
                           double start_x, double start_y, double end_x, double end_y,
                           double target_density = 0.08, double min_detour = 1.0,
                           bool require_blocked = true, int max_attempts = 100,
                           double min_side = 0.6, double max_side = 1.8,
                           double min_gap = 1.6, double clear_radius = 2.0,
                           double inflate_radius = 0.4, int max_tries = 8000,
                           MapInfo* info_out = nullptr);

}  // namespace explore
