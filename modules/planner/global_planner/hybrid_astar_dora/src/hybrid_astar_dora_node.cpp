#include <dora_nav/runtime_trace.hpp>
#include <dora_nav/runtime_test_hook.hpp>
// hybrid_astar_dora_node: global path planner for Ackermann cars (Hybrid-A* with Reeds-Shepp on nav_costmap, see
// hybrid_planner.h); same inputs and outputs as astar_planner_dora_node, plus a heading per pose.
//   argv[1]: JSON config (default <module>/config/hybrid_astar_default.json, robot-neutral and incomplete: a robot's
//            file is rendered over it by tools/profile, apps/<robot>/gen/hybrid_astar.json); env PLANNER_MAP
//            overrides map_yaml
//   inputs : pose (pose_fuser map_base / hdl pose JSON: pose.position, pose.orientation), goal {"id"?,"x","y","yaw"?}
//            (no yaw: facing from the robot to the goal), cancel (cmd_gate), goal_status {"id","state"} (controller; a
//            terminal state stops replanning), scan (LaserScan binary, base_footprint: obstacle layer), tick (optional
//            timer: replanning), replan {"goal_id","seq"} (optional, the controller's request: a plan from the current
//            pose now, answered with "replan_seq": seq in the path)
//   outputs: costmap (nav_costmap/costmap_wire.h: 32-byte header + Nav2 cost bytes; on change <= 1 Hz, resent every 5 s)
//            path {"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y","yaw","dir"}],"error",
//            ("reason"), ("replan_seq"), ("start_escape")} -- dir +1 forward / -1 reverse (hybrid_planner.h);
//            plan_info {"timestamp","goal_id","ok","poses","cusps","length_m",("reason"),("replan_seq"),
//            ("start_escape")} once per plan
//            (not on re-sends; hybrid_core.h planInfo; nav_logger records it, live sizes the goal's time limit)
// A plan is attempted after every input event when one is due (so dataflows without a tick still plan on goal / pose).
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

extern "C" {
#include "node_api.h"
}

#include "costmap_throttle.h"
#include "costmap_wire.h"
#include "hybrid_core.h"

using namespace hybrid_astar;
using nlohmann::json;

int main(int argc, char** argv) {
  const std::string cfg_path = argc > 1 ? argv[1] : std::string(HYBRID_ASTAR_DIR) + "/config/hybrid_astar_default.json";
  HybridConfig cfg; std::string err;
  if (!loadHybridConfig(cfg_path, cfg, err)) { std::cerr << "[hybrid_astar] " << err << "\n"; return 2; }
  if (const char* m = std::getenv("PLANNER_MAP")) cfg.map_yaml = m;
  nav_costmap::OccupancyGrid map;
  if (!nav_costmap::loadMapYaml(cfg.map_yaml, map, err)) { std::cerr << "[hybrid_astar] " << err << "\n"; return 2; }
  std::cout << "[hybrid_astar] " << cfg_path << ": map " << cfg.map_yaml << " (" << map.width << "x" << map.height
            << "), turning radius " << cfg.minimum_turning_radius << " m (planning with "
            << effectiveTurningRadius(cfg) << " m: margin " << cfg.turning_radius_margin << "), reverse "
            << (cfg.allow_reverse ? "allowed" : "not allowed") << ", inflation " << cfg.inflation_radius
            << " m, unknown " << (cfg.unknown_is_lethal ? "blocked" : "free") << ", " << cfg.angle_bins
            << " heading bins, limit " << cfg.max_iterations << " expansions / " << cfg.max_planning_time_s
            << " s, replan " << cfg.replan_period_s << " s, re-send " << cfg.resend_period_s << " s, start escape "
            << (cfg.start_escape_footprint.size() >= 3 && cfg.start_escape_m > 0
                    ? std::to_string(cfg.start_escape_m) + " m"
                    : std::string("off"))
            << ", final approach "
            << (cfg.final_approach_m > 0 ? std::to_string(cfg.final_approach_m) + " m" : std::string("off"))
            << std::endl;
  HybridPlanner planner(cfg, map);
  HybridCore core(planner, cfg.replan_period_s, cfg.resend_period_s);
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[hybrid_astar] no dora context\n"; return 1; }
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  std::optional<nav_costmap::Pose2D> pose;
  json pose_reset,path_reset;dora_nav::runtime_test::DelayedPathHook path_hook;
  unsigned long bad = 0, goals = 0;
  bool info_warned = false;
  astar_planner::CostmapThrottle cm_throttle;
  astar_planner::CostmapTiming cm_timing;  // costmap-check time, reported at most once per 60 s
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
      dora_nav::runtime_test::trace_receive(id,std::string_view(data,len),static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()));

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
          pose_reset=j.value("basis",json::object()).value("reset_ref",json());
          core.onPose(t, *pose);
        } else if (id == "goal") {
          const std::string gid = j.contains("id") && j["id"].is_string() ? j["id"].get<std::string>() : "g" + std::to_string(++goals);
          std::optional<double> yaw;
          if (j.contains("yaw") && j["yaw"].is_number()) yaw = j["yaw"].get<double>();
          core.onGoal(t, gid, j.at("x").get<double>(), j.at("y").get<double>(), yaw, j.value("execution",nlohmann::json()));
          std::cout << "[hybrid_astar] goal " << gid << " (" << j["x"] << ", " << j["y"] << ", yaw "
                    << (yaw ? std::to_string(*yaw) : std::string("from the robot")) << ")" << std::endl;
        } else if (id == "cancel") {
          const std::string gid = j.contains("goal_id") && j["goal_id"].is_string() ? j["goal_id"].get<std::string>() : std::string();
          if (core.onCancel(t, gid, j.value("execution",nlohmann::json()))) std::cout << "[hybrid_astar] cancelled" << std::endl;
          else std::cout << "[hybrid_astar] cancel of " << gid << " ignored: not the goal being planned" << std::endl;
        } else if (id == "replan") {
          core.onReplan(t, j.value("goal_id", std::string()), j.value("seq", -1), j.value("execution",nlohmann::json()));
          std::cout << "[hybrid_astar] replan " << j.value("seq", -1) << " (" << j.value("reason", std::string("?"))
                    << ") for " << j.value("goal_id", std::string("?")) << std::endl;
        } else if (id == "goal_status") {
          const std::string st = j.value("state", "");
          if (st == "SUCCEEDED" || st == "ABORTED" || st == "CANCELED") core.onGoalEnded(t, j.value("id", ""), j.value("execution",nlohmann::json()));
        }
      }
      auto candidate=core.tick(t);
      if(candidate&&core.lastTickPlanned())path_reset=pose_reset;
      const auto hook_now=static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
      if (auto path = path_hook.step(candidate,path_reset,hook_now)) {
        if (dora_send_output(ctx, "path", 4, path->data(), path->size()) != 0) std::cerr << "[hybrid_astar] send failed\n";
        const auto pj = json::parse(*path);
        if (core.lastTickPlanned()) {
          std::cout << "[hybrid_astar] " << hybrid_astar::describePlan(pj, core.lastPlanMs(), core.lastIterations()) << std::endl;
          json info = hybrid_astar::planInfo(pj);
          info["timestamp"] = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
          const std::string s = info.dump();
          // an older dataflow may not declare the output: say so once
          if (dora_send_output(ctx, "plan_info", 9, s.data(), s.size()) != 0 && !info_warned) {
            std::cerr << "[hybrid_astar] cannot send plan_info (not declared in the dataflow?)\n";
            info_warned = true;
          }
        }
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[hybrid_astar] bad '" << id << "' message: " << e.what() << "\n";
    }
    // After every event: the global costmap (static + scan marks + inflation), when due.
    try {
      const auto c0 = std::chrono::steady_clock::now();
      const uint64_t hash = nav_costmap::hashCosts(planner.costmap().costs());
      if (cm_throttle.due(t, hash)) {
        const std::string cm = nav_costmap::serializeCostmap(planner.costmap(), std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
        if (dora_send_output(ctx, "costmap", 7, cm.data(), cm.size()) != 0) std::cerr << "[hybrid_astar] costmap send failed\n";
        cm_throttle.sent(t, hash);
      }
      astar_planner::CostmapTiming::Stats st;
      const auto now_s = std::chrono::steady_clock::now();
      if (cm_timing.add(std::chrono::duration<double>(now_s.time_since_epoch()).count(), std::chrono::duration<double, std::milli>(now_s - c0).count(), st))
        std::cout << "[hybrid_astar] costmap check, last 60 s: max " << st.max_ms << " ms, mean " << st.mean_ms << " ms, " << st.count << " events" << std::endl;
    } catch (const std::exception& e) {
      std::cerr << "[hybrid_astar] costmap: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  return 0;
}
