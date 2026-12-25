#include "planner_config.h"

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

#include "footprint.h"
#include "pose_guard.h"

namespace astar_planner {
using Json = nlohmann::json;
namespace fs = std::filesystem;
double PlannerConfig::inscribedRadius() const {
  if (robot_radius > 0) return robot_radius;
  return footprint.size() >= 3 ? nav_costmap::Footprint(footprint).inscribedRadius() : 0.0;
}

namespace {
void check(bool ok, const std::string& field) {
  if (!ok) throw std::invalid_argument("invalid " + field);
}
void keys(const Json& j, std::initializer_list<std::string> allowed, const char* section) {
  check(j.is_object(), section);
  for (auto it = j.begin(); it != j.end(); ++it)
    check(std::find(allowed.begin(), allowed.end(), it.key()) != allowed.end(),
          std::string(section) + "." + it.key());
}
double number(const Json& v, const char* key, double lo, double hi) {
  check(v.is_number() && v >= lo && v <= hi, key);
  return v.get<double>();
}
bool flag(const Json& j, const char* key) {
  check(j.at(key).is_boolean(), key);
  return j.at(key).get<bool>();
}
std::string pathValue(const Json& j, const char* key) {
  check(j.at(key).is_string(), key);
  auto v = j.at(key).get<std::string>();
  check(!v.empty() && v.find(char(0)) == std::string::npos, key);
  return v;
}
}  // namespace

bool loadPlannerConfig(const std::string& path, PlannerConfig& out, std::string& err) {
  try {
    PlannerConfig c;
    check(fs::file_size(path) <= 1048576, "config size");
    std::ifstream f(path);
    Json j = dora_nav::source::parse_json_strict(std::string(std::istreambuf_iterator<char>(f), {}), 1048576);
    if (j.contains("require_source_binding"))
      c.require_source_binding = dora_nav::source::boolean(j.at("require_source_binding"));
    if (j.contains("pose_source")) {
      check(j.at("pose_source").is_object(), "pose_source");
      c.pose_source = j.at("pose_source");
      PoseGuard validate(c.pose_source);
    }
    check(j.is_object(), "config");
    if (j.contains("interface_version")) {
      auto& v = j.at("interface_version");
      check(v.is_number_integer() && (v == 1 || v == 2), "interface_version");
      c.v2 = v == 2;
    }
    if (j.contains("robot_radius")) c.robot_radius = number(j.at("robot_radius"), "robot_radius", 1e-6, 100);
    if (j.contains("footprint")) {
      auto& a = j.at("footprint");
      check(a.is_array() && a.size() >= 3 && a.size() <= 128, "footprint");
      for (auto& v : a) {
        check(v.is_array() && v.size() == 2, "footprint point");
        c.footprint.push_back({number(v[0], "footprint.x", -100, 100), number(v[1], "footprint.y", -100, 100)});
      }
      check(nav_costmap::Footprint(c.footprint).containsLocal(0, 0), "footprint origin");
      if (c.v2) {
        check(!j.contains("robot_radius"), "robot_radius with footprint");
        for (auto v : c.footprint)
          check(std::count(c.footprint.begin(), c.footprint.end(), v) == 1, "duplicate footprint vertex");
        // Strictly convex and consistently wound around the base.
        for (size_t i = 0; i < a.size(); i++) {
          auto p = c.footprint[i], q = c.footprint[(i + 1) % a.size()];
          for (auto r : c.footprint)
            if (r != p && r != q)
              check(((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])) * (p[0] * q[1] - p[1] * q[0]) >
                        0,
                    "footprint convexity");
        }
      }
    }
    check(c.inscribedRadius() > 0, "robot_radius or footprint");
    if (c.v2) {
      keys(j,
           {"require_source_binding", "pose_source", "interface_version", "map_set", "robot_radius", "footprint", "unknown_is_lethal",
            "cost_scaling", "planning", "smoothing", "require_loc_status", "debug", "obstacle", "clearance_radius",
            "clearance_penalty", "publish_costmap", "publish_pose_ready", "_comment"},
           "config");
      auto dir = fs::absolute(path).parent_path();
      c.map_yaml = (dir / pathValue(j, "map_set") / "map.yaml").string();
      auto& p = j.at("planning");
      auto& s = j.at("smoothing");
      keys(p, {"inflation_radius_m", "free_cell_search_radius_m", "replan"}, "planning");
      keys(s, {"enabled", "resample_interval_m"}, "smoothing");
      c.inflation_radius = number(p.at("inflation_radius_m"), "inflation_radius_m", 0, 100);
      c.goal_tolerance = number(p.at("free_cell_search_radius_m"), "free_cell_search_radius_m", 0, 100);
      check(p.at("replan") == "on_goal" || p.at("replan") == "on_goal_and_blocked", "replan");
      c.replan_changes = p.at("replan") == "on_goal_and_blocked";
      c.replan_period_s = 0;
      c.smoothing = flag(s, "enabled");
      c.resample_m = number(s.at("resample_interval_m"), "resample_interval_m", .001, 100);
      c.require_loc_status = flag(j, "require_loc_status");
      c.publish_costmap = j.contains("publish_costmap") && flag(j, "publish_costmap");
      c.publish_pose_ready = j.contains("publish_pose_ready") && flag(j, "publish_pose_ready");
      c.unknown_is_lethal = flag(j, "unknown_is_lethal");
      c.cost_scaling = number(j.at("cost_scaling"), "cost_scaling", 0, 10000);
      if (j.contains("debug")) {
        auto& d = j.at("debug");
        keys(d, {"write_path_files", "directory"}, "debug");
        if (flag(d, "write_path_files")) {
          c.debug_dir = pathValue(d, "directory");
          check(fs::path(c.debug_dir).is_absolute() && fs::is_directory(c.debug_dir) &&
                    access(c.debug_dir.c_str(), W_OK | X_OK) == 0,
                "debug.directory " + c.debug_dir);
        }
      }
    } else {
      check(!j.contains("map_set") && !j.contains("planning") && !j.contains("smoothing"), "interface_version");
      c.map_yaml = pathValue(j, "map_yaml");
      c.inflation_radius = j.value("inflation_radius", c.inflation_radius);
      c.cost_scaling = j.value("cost_scaling", c.cost_scaling);
      c.goal_tolerance = j.value("goal_tolerance", c.goal_tolerance);
      c.replan_period_s = j.value("replan_period_s", c.replan_period_s);
      c.resample_m = j.value("resample_m", c.resample_m);
      c.unknown_is_lethal = j.value("unknown_is_lethal", c.unknown_is_lethal);
      check(c.cost_scaling >= 0 && c.cost_scaling <= 10000, "cost_scaling");
      check(c.goal_tolerance >= 0 && c.goal_tolerance <= 100, "goal_tolerance");
      check(c.resample_m == 0 || (c.resample_m >= .001 && c.resample_m <= 100), "resample_m");
      check(c.replan_period_s >= 0 && c.replan_period_s <= 86400, "replan_period_s");
    }
    check(c.inflation_radius >= c.inscribedRadius() && c.inflation_radius <= 100, "inflation_radius");
    if (j.contains("clearance_radius"))
      c.clearance_radius = number(j.at("clearance_radius"), "clearance_radius", 0, 100);
    if (j.contains("clearance_penalty"))
      c.clearance_penalty = number(j.at("clearance_penalty"), "clearance_penalty", 0, 1e6);
    if (j.contains("obstacle")) {
      auto& o = j.at("obstacle");
      if (c.v2) keys(o, {"obstacle_max_range", "raytrace_max_range"}, "obstacle");
      if (o.contains("obstacle_max_range"))
        c.obstacle.obstacle_max_range = number(o.at("obstacle_max_range"), "obstacle_max_range", 0, 100);
      if (o.contains("raytrace_max_range"))
        c.obstacle.raytrace_max_range = number(o.at("raytrace_max_range"), "raytrace_max_range", 0, 100);
    }
    out = std::move(c);
    return true;
  } catch (const std::exception& e) {
    err = path + ": " + e.what();
    return false;
  }
}
}  // namespace astar_planner
