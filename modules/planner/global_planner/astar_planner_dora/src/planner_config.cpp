#include "planner_config.h"

#include <fstream>

#include <nlohmann/json.hpp>

#include "footprint.h"

namespace astar_planner {

double PlannerConfig::inscribedRadius() const {
  if (robot_radius > 0) return robot_radius;
  return footprint.size() >= 3 ? nav_costmap::Footprint(footprint).inscribedRadius() : 0.0;
}

bool loadPlannerConfig(const std::string& path, PlannerConfig& c, std::string& err) {
  std::ifstream f(path);
  if (!f) { err = "cannot open " + path; return false; }
  try {
    nlohmann::json j; f >> j;
    c.map_yaml = j.at("map_yaml").get<std::string>();
    if (j.contains("footprint")) {
      c.footprint.clear();
      for (const auto& v : j["footprint"]) c.footprint.push_back({v.at(0).get<double>(), v.at(1).get<double>()});
    }
    c.robot_radius = j.value("robot_radius", c.robot_radius);
    c.inflation_radius = j.value("inflation_radius", c.inflation_radius);
    c.cost_scaling = j.value("cost_scaling", c.cost_scaling);
    c.goal_tolerance = j.value("goal_tolerance", c.goal_tolerance);
    c.replan_period_s = j.value("replan_period_s", c.replan_period_s);
    c.resample_m = j.value("resample_m", c.resample_m);
    c.unknown_is_lethal = j.value("unknown_is_lethal", c.unknown_is_lethal);
    c.clearance_radius = j.value("clearance_radius", c.clearance_radius);
    c.clearance_penalty = j.value("clearance_penalty", c.clearance_penalty);
    if (j.contains("obstacle")) {
      c.obstacle.obstacle_max_range = j["obstacle"].value("obstacle_max_range", c.obstacle.obstacle_max_range);
      c.obstacle.raytrace_max_range = j["obstacle"].value("raytrace_max_range", c.obstacle.raytrace_max_range);
    }
  } catch (const std::exception& e) { err = path + ": " + e.what(); return false; }
  if (c.robot_radius <= 0 && c.footprint.size() < 3) { err = path + ": needs a footprint (>= 3 vertices) or robot_radius"; return false; }
  return true;
}

}  // namespace astar_planner
