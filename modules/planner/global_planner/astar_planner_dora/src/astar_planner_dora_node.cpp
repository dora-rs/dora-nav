// argv[1] selects the shared A* configuration. See README for the two wire contracts.
// v1 uses periodic PlannerCore::tick. v2 pairs sensor inputs in PlanningSession.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>

#include <dora_nav/source_dora.hpp>

#include "costmap_throttle.h"
#include "costmap_wire.h"
#include "debug_writer.h"
#include "planning_session.h"

using namespace astar_planner;
using nlohmann::json;

namespace src = dora_nav::source;

namespace {
// Resolve the two producers from the same manifest that is challenged by
// navcmd. The planner's own instance is only its handshake identity.
std::unique_ptr<src::SourceBootstrap> activate(void* ctx, PoseGuard& guard, uint64_t& tick_timeout) {
  auto spec = src::source_file(std::getenv("NAV_SOURCE_BINDING"));
  src::fields(spec, {"manifest", "node_id"});
  const auto& manifest = spec.at("manifest");
  const auto& nodes = manifest.at("nodes");
  const auto& fuser = nodes.at("pose_fuser");
  if (spec.at("node_id") != "astar_planner" || fuser.at("frame") != "map" || !src::boolean(manifest.at("simulated")))
    throw std::invalid_argument("planner source scope");
  auto binding = std::make_unique<src::SourceBootstrap>(
      manifest, "astar_planner", src::kernel_id("/proc/sys/kernel/random/uuid"),
      src::kernel_id("/proc/sys/kernel/random/boot_id"), src::source_file(std::getenv("NAV_SOURCE_CONFIG")));
  const auto start = src::source_now(), timeout = dora_nav::execution::uint64(manifest.at("timeout_ns"));
  if (timeout > UINT64_MAX - start) throw std::invalid_argument("startup deadline overflow");
  src::await_source_activation(ctx, *binding, start + timeout);
  auto context = binding->take_context();
  tick_timeout = context.tick_timeout_ns;
  if (!tick_timeout || context.output.frame != "map") throw std::invalid_argument("planner source config");
  guard.bind(std::move(context.policy), src::id(fuser.at("source_ids").at(0)), src::id(fuser.at("config_revision")),
             src::id(nodes.at("navcmd").at("source_ids").at(0)));
  return binding;
}
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg_path =
      argc > 1 ? argv[1] : std::string(ASTAR_PLANNER_DIR) + "/config/astar_planner_config.json";
  PlannerConfig cfg;
  std::string err;
  if (!loadPlannerConfig(cfg_path, cfg, err)) {
    std::cerr << "[astar_planner] " << err << "\n";
    return 2;
  }
  if (const char* m = std::getenv("PLANNER_MAP")) {
    if (cfg.v2) {
      std::cerr << cfg_path << ": PLANNER_MAP conflicts with map_set" << std::endl;
      return 2;
    }
    cfg.map_yaml = m;
  }
  nav_costmap::OccupancyGrid map;
  if (!loadPlannerMap(cfg, map, err)) {
    std::cerr << "[astar_planner] " << err << "\n";
    return 2;
  }
  std::cout << "[astar_planner] " << cfg_path << ": map " << cfg.map_yaml << " (" << map.width << "x" << map.height
            << "), inscribed " << cfg.inscribedRadius() << " m, inflation " << cfg.inflation_radius
            << " m, unknown " << (cfg.unknown_is_lethal ? "blocked" : "free") << ", replan " << cfg.replan_period_s
            << " s" << std::endl;
  GlobalPlanner planner(cfg, map);
  PlannerCore core(planner, cfg.replan_period_s);
  const bool runtime = cfg.require_source_binding || std::getenv("NAV_SOURCE_CONFIG") ||
                       std::getenv("NAV_SOURCE_BINDING");
  if (runtime && (!cfg.pose_source.is_null() || !std::getenv("NAV_SOURCE_CONFIG") ||
                  !std::getenv("NAV_SOURCE_BINDING"))) {
    std::cerr << "[astar_planner] missing or conflicting source configuration\n";
    return 2;
  }
  DebugWriter debug(cfg.debug_dir);
  const bool publish = cfg.publish_costmap;
  void* ctx = init_dora_context_from_env();
  if (!ctx) {
    std::cerr << "[astar_planner] no dora context\n";
    return 1;
  }
  PoseGuard guard(cfg.pose_source);
  std::unique_ptr<src::SourceBootstrap> binding;
  uint64_t tick_timeout = 0, last_tick = 0;
  if (runtime) {
    try {
      binding = activate(ctx, guard, tick_timeout);
      last_tick = src::source_now();
    } catch (const std::exception& e) {
      std::cerr << "[astar_planner] source startup: " << e.what() << "\n";
      free_dora_context(ctx);
      return 2;
    }
  }
  std::optional<PlanningSession> session;
  if (cfg.v2) session.emplace(planner, core, std::move(guard));
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  unsigned long bad = 0, goals = 0;
  CostmapThrottle cm_throttle;
  CostmapTiming cm_timing;  // costmap-check time, reported at most once per 60 s
  while (true) {
    void* ev = src::next_source_event(ctx, binding.get());
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) {
      free_dora_event(ev);
      break;
    }
    if (ty != DoraEventType_Input) {
      free_dora_event(ev);
      continue;
    }
    char* id_ptr;
    size_t id_len;
    read_dora_input_id(ev, &id_ptr, &id_len);
    const std::string id(id_ptr, id_len);
    char* data;
    size_t len;
    read_dora_input_data(ev, &data, &len);
    if (binding) {
      const auto at = src::source_now();
      if (at < last_tick || at - last_tick >= tick_timeout) {
        binding->abort("tick_timeout");
        free_dora_event(ev);
        break;
      }
      if (id == "tick") last_tick = at;
    }
    const double t = now();
    try {
      if (cfg.v2) {
        auto reply = session->input(t, id, data, len);
        if (!session->readyHeader().is_null()) {
          auto ack = session->readyHeader().dump();
          if (dora_send_output(ctx, "pose_ready", 10, ack.data(), ack.size()) != 0) {
            std::cerr << "pose_ready send failed" << std::endl;
            free_dora_event(ev);
            free_dora_context(ctx);
            return 3;
          }
        }
        if (reply) {
          if (!reply->path.is_null()) {
            auto wire = reply->path.dump();
            // The final check follows both the acknowledgement and serialization.
            if (session->confirmPath(*reply)) {
              if (dora_send_output(ctx, "path", 4, wire.data(), wire.size()) != 0) {
                reply->fail("path_send_failed");
                std::cerr << "[astar_planner] path send failed" << std::endl;
              } else if (!cfg.debug_dir.empty()) {
                debug.write(core.goalId(), reply->status.at("plan_id").get<uint64_t>(), std::move(wire));
              }
            }
          }
          auto status = reply->status.dump();
          if (dora_send_output(ctx, "plan_status", 11, status.data(), status.size()) != 0) {
            std::cerr << "[astar_planner] plan_status send failed" << std::endl;
            free_dora_event(ev);
            free_dora_context(ctx);
            return 3;
          }
        }
      } else {
        if (id == "pose" || (binding && id == "initialpose")) {
          try {
            if (id == "initialpose") {
              if (guard.reset(data, len)) core.invalidatePose();
            } else if (auto value = guard.read(data, len, false)) {
              core.onSample(std::move(*value));
            }
          } catch (...) {
            core.invalidatePose();
            throw;
          }
        } else if (id == "scan") {
          nav_costmap::LaserScan s;
          if (len <= 1048576 && nav_costmap::parseScan(reinterpret_cast<const uint8_t*>(data), len, s)) {
            auto pose = core.currentPose();
            if (pose && std::abs(pose->x) <= 1e6 && std::abs(pose->y) <= 1e6) planner.onScan(*pose, s);
          }
        } else if (id != "tick" && len > 0) {
          const json j = json::parse(data, data + len);
          if (id == "goal") {
            const std::string gid = j.contains("id") && j["id"].is_string() ? j["id"].get<std::string>()
                                                                            : "g" + std::to_string(++goals);
            core.onGoal(t, gid, j.at("x").get<double>(), j.at("y").get<double>(), j.value("execution", json()));
            std::cout << "[astar_planner] goal " << gid << " (" << j["x"] << ", " << j["y"] << ")" << std::endl;
          } else if (id == "cancel") {
            const std::string gid = j.contains("goal_id") && j["goal_id"].is_string()
                                        ? j["goal_id"].get<std::string>()
                                        : std::string();
            if (core.onCancel(t, gid, j.value("execution", json())))
              std::cout << "[astar_planner] cancelled" << std::endl;
            else
              std::cout << "[astar_planner] cancel of " << gid << " ignored: not the goal being planned"
                        << std::endl;
          } else if (id == "goal_status") {
            const std::string st = j.value("state", "");
            if (st == "SUCCEEDED" || st == "ABORTED" || st == "CANCELED")
              core.onGoalEnded(t, j.value("id", ""), j.value("execution", json()));
          }
        }
        if (auto path = core.tick(t); path && core.confirmPlan()) {
          if (dora_send_output(ctx, "path", 4, path->data(), path->size()) != 0)
            std::cerr << "[astar_planner] send failed\n";
          const auto pj = json::parse(*path);
          if (pj["error"].get<bool>())
            std::cout << "[astar_planner] no plan for " << pj["goal_id"] << ": " << pj["reason"] << std::endl;
        }
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[astar_planner] bad '" << id << "' message: " << e.what() << "\n";
    }
    // After every event: the global costmap (static + scan marks + inflation), when due.
    if (publish) try {
        const auto c0 = std::chrono::steady_clock::now();
        const uint64_t hash = nav_costmap::hashCosts(planner.costmap().costs());
        if (cm_throttle.due(t, hash)) {
          const std::string cm = nav_costmap::serializeCostmap(
              planner.costmap(),
              std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count());
          if (dora_send_output(ctx, "costmap", 7, cm.data(), cm.size()) != 0) {
            if (cm_throttle.failed(t))
              std::cerr << "[astar_planner] costmap send failed, retrying on later input" << std::endl;
          } else
            cm_throttle.sent(t, hash);
        }
        CostmapTiming::Stats st;
        const auto now_s = std::chrono::steady_clock::now();
        if (cm_timing.add(std::chrono::duration<double>(now_s.time_since_epoch()).count(),
                          std::chrono::duration<double, std::milli>(now_s - c0).count(), st))
          std::cout << "[astar_planner] costmap check, last 60 s: max " << st.max_ms << " ms, mean " << st.mean_ms
                    << " ms, " << st.count << " events" << std::endl;
      } catch (const std::exception& e) {
        std::cerr << "[astar_planner] costmap: " << e.what() << "\n";
      }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  if (binding && binding->failed()) {
    std::cerr << "[astar_planner] source session ended: " << binding->reason() << "\n";
    // The C API reports anonymous input closure during normal graph shutdown.
    if (binding->reason() != "source_input_closed_or_stopped") return 3;
  }
  return 0;
}
