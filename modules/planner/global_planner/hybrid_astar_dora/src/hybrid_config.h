// HybridConfig -- JSON parameters of the Hybrid-A* planner node (config/hybrid_astar_default.json lists every key).
//   {"map_yaml", "footprint":[[x,y]..] (>= 3 vertices, in the base frame: the rear axle centre of an Ackermann car),
//    "minimum_turning_radius" (m, > 0), "turning_radius_margin" (m, >= 0: the search plans with
//    minimum_turning_radius + this), "allow_reverse", "inflation_radius", "cost_scaling", "unknown_is_lethal",
//    "obstacle":{"obstacle_max_range","raytrace_max_range"}, "replan_period_s" (0 = plan once per goal),
//    "resend_period_s" (>= 0; with replan_period_s 0, re-send the plan every this many s; 0 = never),
//    "goal_tolerance_xy", "goal_tolerance_yaw", "reverse_penalty", "change_penalty", "non_straight_penalty",
//    "cost_penalty", "analytic_expansion_ratio", "angle_bins", "max_iterations", "max_on_approach_iterations",
//    "max_planning_time_s", "resample_m" (<= 0: the search's poses as they are),
//    "start_escape_footprint":[[x,y]..] ([] = off, else >= 3 vertices: the footprint a start may keep clear instead
//    of "footprint" -- tools/profile renders the body grown by the stop zone only), "start_escape_m" (m, >= 0; 0 =
//    off: how far from the start that applies; hybrid_planner.h "start escape")}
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
  double turning_radius_margin = 0.2;  // m; the planner uses minimum_turning_radius + this (headroom for the controller)
  bool allow_reverse = true;
  double inflation_radius = 0.35, cost_scaling = 3.0;
  bool unknown_is_lethal = true;
  nav_costmap::ObstacleParams obstacle;
  double replan_period_s = 0.0;
  double resend_period_s = 1.0;  // s; re-send an unchanged successful plan when not replanning (0 = never)
  double goal_tolerance_xy = 0.10, goal_tolerance_yaw = 0.10;
  double reverse_penalty = 2.0, change_penalty = 1.0, non_straight_penalty = 1.2, cost_penalty = 2.0,
         analytic_expansion_ratio = 3.5;
  int angle_bins = 72, max_iterations = 200000, max_on_approach_iterations = 1000;
  double max_planning_time_s = 2.0;
  double resample_m = 0.10;
  // Start escape (hybrid_planner.h): a start whose footprint collides but whose start_escape_footprint does not is
  // planned from; within start_escape_m of it a pose may collide with the footprint as long as start_escape_footprint
  // is clear and no more collision cells lie under the footprint than at the start. Empty footprint or 0 m: off.
  std::vector<std::array<double, 2>> start_escape_footprint;
  double start_escape_m = 1.0;
  // Final approach (hybrid_planner.h): 0 = off.
  double final_approach_m = 0.0;
};

// The radius the search plans with.
inline double effectiveTurningRadius(const HybridConfig& c) { return c.minimum_turning_radius + c.turning_radius_margin; }

bool loadHybridConfig(const std::string& path, HybridConfig& out, std::string& err);

}  // namespace hybrid_astar
