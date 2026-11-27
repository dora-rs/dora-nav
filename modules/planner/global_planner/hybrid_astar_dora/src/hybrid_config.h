// HybridConfig -- JSON parameters of the Hybrid-A* planner node (config/hybrid_astar_default.json lists every key).
//   {"map_yaml", "footprint":[[x,y]..] (>= 3 vertices, in the base frame: the rear axle centre of an Ackermann car),
//    "minimum_turning_radius" (m, > 0), "allow_reverse", "inflation_radius", "cost_scaling", "unknown_is_lethal",
//    "obstacle":{"obstacle_max_range","raytrace_max_range"}, "replan_period_s" (0 = plan once per goal),
//    "goal_tolerance_xy", "goal_tolerance_yaw", "reverse_penalty", "change_penalty", "non_straight_penalty",
//    "cost_penalty", "analytic_expansion_ratio", "angle_bins", "max_iterations", "max_on_approach_iterations",
//    "max_planning_time_s", "resample_m" (<= 0: the search's poses as they are)}
// The inscribed radius of the inflation is the footprint's (origin to the nearest edge).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "costmap2d.h"

namespace hybrid_astar {

struct HybridConfig {
  std::string map_yaml;
  std::vector<std::array<double, 2>> footprint;
  double minimum_turning_radius = 0;
  bool allow_reverse = true;
  double inflation_radius = 0.35, cost_scaling = 3.0;
  bool unknown_is_lethal = true;
  nav_costmap::ObstacleParams obstacle;
  double replan_period_s = 0.0;
  double goal_tolerance_xy = 0.10, goal_tolerance_yaw = 0.10;
  double reverse_penalty = 2.0, change_penalty = 1.0, non_straight_penalty = 1.2, cost_penalty = 2.0,
         analytic_expansion_ratio = 3.5;
  int angle_bins = 72, max_iterations = 200000, max_on_approach_iterations = 1000;
  double max_planning_time_s = 2.0;
  double resample_m = 0.10;
};

bool loadHybridConfig(const std::string& path, HybridConfig& out, std::string& err);

}  // namespace hybrid_astar
