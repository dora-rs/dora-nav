#include "hybrid_config.h"

#include <fstream>

#include <nlohmann/json.hpp>

namespace hybrid_astar {

bool loadHybridConfig(const std::string& path, HybridConfig& c, std::string& err) {
  std::ifstream f(path);
  if (!f) { err = "cannot open " + path; return false; }
  try {
    nlohmann::json j; f >> j;
    c.map_yaml = j.at("map_yaml").get<std::string>();
    if (j.contains("footprint")) {
      c.footprint.clear();
      for (const auto& v : j["footprint"]) c.footprint.push_back({v.at(0).get<double>(), v.at(1).get<double>()});
    }
    c.minimum_turning_radius = j.value("minimum_turning_radius", c.minimum_turning_radius);
    c.turning_radius_margin = j.value("turning_radius_margin", c.turning_radius_margin);
    c.allow_reverse = j.value("allow_reverse", c.allow_reverse);
    c.inflation_radius = j.value("inflation_radius", c.inflation_radius);
    c.cost_scaling = j.value("cost_scaling", c.cost_scaling);
    c.unknown_is_lethal = j.value("unknown_is_lethal", c.unknown_is_lethal);
    if (j.contains("obstacle")) {
      c.obstacle.obstacle_max_range = j["obstacle"].value("obstacle_max_range", c.obstacle.obstacle_max_range);
      c.obstacle.raytrace_max_range = j["obstacle"].value("raytrace_max_range", c.obstacle.raytrace_max_range);
    }
    c.replan_period_s = j.value("replan_period_s", c.replan_period_s);
    c.resend_period_s = j.value("resend_period_s", c.resend_period_s);
    c.goal_tolerance_xy = j.value("goal_tolerance_xy", c.goal_tolerance_xy);
    c.goal_tolerance_yaw = j.value("goal_tolerance_yaw", c.goal_tolerance_yaw);
    c.reverse_penalty = j.value("reverse_penalty", c.reverse_penalty);
    c.change_penalty = j.value("change_penalty", c.change_penalty);
    c.non_straight_penalty = j.value("non_straight_penalty", c.non_straight_penalty);
    c.cost_penalty = j.value("cost_penalty", c.cost_penalty);
    c.analytic_expansion_ratio = j.value("analytic_expansion_ratio", c.analytic_expansion_ratio);
    c.angle_bins = j.value("angle_bins", c.angle_bins);
    c.max_iterations = j.value("max_iterations", c.max_iterations);
    c.max_on_approach_iterations = j.value("max_on_approach_iterations", c.max_on_approach_iterations);
    c.max_planning_time_s = j.value("max_planning_time_s", c.max_planning_time_s);
    c.resample_m = j.value("resample_m", c.resample_m);
    if (j.contains("start_escape_footprint")) {
      c.start_escape_footprint.clear();
      for (const auto& v : j["start_escape_footprint"])
        c.start_escape_footprint.push_back({v.at(0).get<double>(), v.at(1).get<double>()});
    }
    c.start_escape_m = j.value("start_escape_m", c.start_escape_m);
    c.final_approach_m = j.value("final_approach_m", c.final_approach_m);
  } catch (const std::exception& e) { err = path + ": " + e.what(); return false; }
  if (!(c.minimum_turning_radius > 0)) {
    err = path + ": minimum_turning_radius must be > 0 (m; the robot profile derives it)";
    return false;
  }
  if (!(c.turning_radius_margin >= 0)) {
    err = path + ": turning_radius_margin must be >= 0 (m)";
    return false;
  }
  if (!(c.resend_period_s >= 0)) {
    err = path + ": resend_period_s must be >= 0 (s; 0 = never re-send)";
    return false;
  }
  if (c.footprint.size() < 3) { err = path + ": needs a footprint (>= 3 vertices)"; return false; }
  if (c.start_escape_footprint.size() == 1 || c.start_escape_footprint.size() == 2) {
    err = path + ": start_escape_footprint must be [] (off) or >= 3 vertices";
    return false;
  }
  if (!(c.start_escape_m >= 0)) {
    err = path + ": start_escape_m must be >= 0 (m; 0 = off)";
    return false;
  }
  if (!(c.final_approach_m >= 0)) {
    err = path + ": final_approach_m must be >= 0 (m; 0 = off)";
    return false;
  }
  if (c.angle_bins < 1 || c.max_iterations < 1 || !(c.max_planning_time_s > 0)) {
    err = path + ": angle_bins, max_iterations and max_planning_time_s must be > 0";
    return false;
  }
  return true;
}

}  // namespace hybrid_astar
