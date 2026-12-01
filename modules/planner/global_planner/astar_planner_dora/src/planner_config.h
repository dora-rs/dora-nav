// PlannerConfig -- JSON parameters of the A* planner node.
//   {"map_yaml", "footprint":[[x,y]..] | "robot_radius", "inflation_radius", "cost_scaling", "goal_tolerance",
//    "replan_period_s" (0 = plan once per goal), "resample_m", "unknown_is_lethal", "clearance_radius",
//    "clearance_penalty", "obstacle":{"obstacle_max_range",
//    "raytrace_max_range"}}
// The inscribed radius is robot_radius when given (> 0), else the footprint's.
#pragma once

#include <array>
#include <string>
#include <vector>

#include "costmap2d.h"

namespace astar_planner {

struct PlannerConfig {
  std::string map_yaml;
  std::vector<std::array<double, 2>> footprint;
  double robot_radius = 0;
  double inflation_radius = 0.55, cost_scaling = 3.0, goal_tolerance = 0.3, replan_period_s = 1.0, resample_m = 0.10;
  bool unknown_is_lethal = true;
  // clearance band: every step into a cell closer than clearance_radius to a lethal cell costs clearance_penalty x its
  // length more (0 = off). E.g. 0.30 m = a footprint half width of 0.20 + the stop zone's 0.10 m.
  double clearance_radius = 0, clearance_penalty = 0;
  nav_costmap::ObstacleParams obstacle;
  double inscribedRadius() const;
};

bool loadPlannerConfig(const std::string& path, PlannerConfig& out, std::string& err);

}  // namespace astar_planner
