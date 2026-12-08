// astar_planner_dora_node: global path planner (A* with Nav2 NavFn costs on nav_costmap, see global_planner.h).
//   argv[1]: JSON config (default <module>/config/astar_planner_config.json, the original node's behaviour; a robot's
//            file is rendered over it by tools/profile, apps/<robot>/gen/astar_planner.json); env PLANNER_MAP
//            overrides map_yaml
//   inputs : pose (pose_fuser map_base / hdl pose JSON: pose.position, pose.orientation), goal {"id"?,"x","y",...},
//            cancel {"reason","goal_id"?} (cmd_gate), goal_status {"id","state"} (controller; a terminal state stops replanning),
//            scan (LaserScan binary, base_footprint: obstacle layer), tick (optional timer: replanning)
//   outputs: costmap (nav_costmap/costmap_wire.h: 32-byte header + Nav2 cost bytes; on change <= 1 Hz, resent every 5 s)
//            path {"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y"}],"error",("reason")}
// A plan is attempted after every input event when one is due (so dataflows without a tick still plan on goal / pose).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

#include <nlohmann/json.hpp>

extern "C" {
#include "node_api.h"
}

#include "costmap_throttle.h"
#include "costmap_wire.h"
#include "planner_core.h"

using namespace astar_planner;
using nlohmann::json;

int main(int argc, char** argv) {
  const std::string cfg_path = argc > 1 ? argv[1] : std::string(ASTAR_PLANNER_DIR) + "/config/astar_planner_config.json";
  PlannerConfig cfg; std::string err;
  if (!loadPlannerConfig(cfg_path, cfg, err)) { std::cerr << "[astar_planner] " << err << "\n"; return 2; }
  if (const char* m = std::getenv("PLANNER_MAP")) cfg.map_yaml = m;
  nav_costmap::OccupancyGrid map;
  if (!nav_costmap::loadMapYaml(cfg.map_yaml, map, err)) { std::cerr << "[astar_planner] " << err << "\n"; return 2; }
  std::cout << "[astar_planner] " << cfg_path << ": map " << cfg.map_yaml << " (" << map.width << "x" << map.height
            << "), inscribed " << cfg.inscribedRadius() << " m, inflation " << cfg.inflation_radius << " m, unknown "
            << (cfg.unknown_is_lethal ? "blocked" : "free") << ", replan " << cfg.replan_period_s << " s" << std::endl;
  GlobalPlanner planner(cfg, map);
  PlannerCore core(planner, cfg.replan_period_s);
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[astar_planner] no dora context\n"; return 1; }
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  std::optional<nav_costmap::Pose2D> pose;
  unsigned long bad = 0, goals = 0;
  CostmapThrottle cm_throttle;
  CostmapTiming cm_timing;  // costmap-check time, reported at most once per 60 s
  while (true) {
    void* ev = dora_next_event(ctx);
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) { free_dora_event(ev); break; }
    if (ty != DoraEventType_Input) { free_dora_event(ev); continue; }
    char* id_ptr; size_t id_len; read_dora_input_id(ev, &id_ptr, &id_len);
    const std::string id(id_ptr, id_len);
    char* data; size_t len; read_dora_input_data(ev, &data, &len);
    const double t = now();
    try {
      if (id == "scan") {
        nav_costmap::LaserScan s;
        if (pose && nav_costmap::parseScan(reinterpret_cast<const uint8_t*>(data), len, s)) planner.onScan(*pose, s);
      } else if (id != "tick" && len > 0) {
        const json j = json::parse(data, data + len);
        if (id == "pose") {
          const auto& p = j.at("pose").at("position"); const auto& q = j.at("pose").at("orientation");
          const double qx = q.at("x"), qy = q.at("y"), qz = q.at("z"), qw = q.at("w");
          pose = nav_costmap::Pose2D{p.at("x").get<double>(), p.at("y").get<double>(), std::atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))};
          core.onPose(t, *pose);
        } else if (id == "goal") {
          const std::string gid = j.contains("id") && j["id"].is_string() ? j["id"].get<std::string>() : "g" + std::to_string(++goals);
          core.onGoal(t, gid, j.at("x").get<double>(), j.at("y").get<double>(), j.value("execution",json()));
          std::cout << "[astar_planner] goal " << gid << " (" << j["x"] << ", " << j["y"] << ")" << std::endl;
        } else if (id == "cancel") {
          const std::string gid = j.contains("goal_id") && j["goal_id"].is_string() ? j["goal_id"].get<std::string>() : std::string();
          if (core.onCancel(t, gid, j.value("execution",json()))) std::cout << "[astar_planner] cancelled" << std::endl;
          else std::cout << "[astar_planner] cancel of " << gid << " ignored: not the goal being planned" << std::endl;
        } else if (id == "goal_status") {
          const std::string st = j.value("state", "");
          if (st == "SUCCEEDED" || st == "ABORTED" || st == "CANCELED") core.onGoalEnded(t, j.value("id", ""), j.value("execution",json()));
        }
      }
      if (auto path = core.tick(t)) {
        if (dora_send_output(ctx, "path", 4, path->data(), path->size()) != 0) std::cerr << "[astar_planner] send failed\n";
        const auto pj = json::parse(*path);
        if (pj["error"].get<bool>()) std::cout << "[astar_planner] no plan for " << pj["goal_id"] << ": " << pj["reason"] << std::endl;
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[astar_planner] bad '" << id << "' message: " << e.what() << "\n";
    }
    // After every event: the global costmap (static + scan marks + inflation), when due.
    try {
      const auto c0 = std::chrono::steady_clock::now();
      const uint64_t hash = nav_costmap::hashCosts(planner.costmap().costs());
      if (cm_throttle.due(t, hash)) {
        const std::string cm = nav_costmap::serializeCostmap(planner.costmap(), std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
        if (dora_send_output(ctx, "costmap", 7, cm.data(), cm.size()) != 0) std::cerr << "[astar_planner] costmap send failed\n";
        cm_throttle.sent(t, hash);
      }
      CostmapTiming::Stats st;
      const auto now_s = std::chrono::steady_clock::now();
      if (cm_timing.add(std::chrono::duration<double>(now_s.time_since_epoch()).count(), std::chrono::duration<double, std::milli>(now_s - c0).count(), st))
        std::cout << "[astar_planner] costmap check, last 60 s: max " << st.max_ms << " ms, mean " << st.mean_ms << " ms, " << st.count << " events" << std::endl;
    } catch (const std::exception& e) {
      std::cerr << "[astar_planner] costmap: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  return 0;
}
