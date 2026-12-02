// sim2d_dora_node (Plan 7 M4): 2D kinematic simulator for closed-loop navigation tests (sim2d.h). One integration step
// per tick on this node's monotonic clock; the pose is ground truth in the map frame (perfect localization), unless
// the config has the optional realism groups (sim2d.h SimConfig: actuator, pose_error; then map_base carries the
// pose error and sim_state stays the truth).
//   argv[1] or env SIM2D_CONFIG: JSON config (default <module>/config/sim2d_default.json: robot-neutral, no map, so the
//            node refuses to start without a config or SIM2D_MAP); env SIM2D_MAP overrides map_yaml
//   inputs : cmd_vel {"linear":{"x"},"angular":{"z"}}, tick (dora/timer/millis/50)
//   outputs: map_base  Odometry JSON as pose_fuser (frame map, child base_footprint, twist v / w), every tick
//            scan      LaserScan binary (nav_costmap), every 2nd tick
//            sim_state {"timestamp","x","y","yaw","v","w","collisions","clearance","min_clearance"}, every tick
//            scan_sensor  scan.sensor/v1 (sim2d.h SensorScan: every ray cast now, stamp = now, time_increment 0), every
//                         scan_sensor.period_ticks ticks -- only with the config group scan_sensor (nav modules P2)
//            odom      odom.wheel/v2 JSON (frame wheel_odom -> wheel_base_footprint, header.stamp_mono), every tick --
//                         only with the config group odom
//            Without either group the outputs are exactly as before.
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

#include "sim2d.h"

using namespace sim2d_dora;
using nlohmann::json;

namespace {
void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0) std::cerr << "[sim2d] failed to send " << id << "\n";
}
}  // namespace

int main(int argc, char** argv) {
  const char* env_cfg = std::getenv("SIM2D_CONFIG");
  const std::string cfg_path = argc > 1 ? argv[1] : env_cfg ? env_cfg : std::string(SIM2D_DORA_DIR) + "/config/sim2d_default.json";
  SimConfig cfg; std::string err;
  if (!loadSimConfig(cfg_path, cfg, err)) { std::cerr << "[sim2d] " << err << "\n"; return 2; }
  if (const char* m = std::getenv("SIM2D_MAP")) cfg.map_yaml = m;
  if (cfg.map_yaml.empty()) {
    std::cerr << "[sim2d] " << cfg_path << " names no map: give the rendered sim2d.json (argv[1] or SIM2D_CONFIG; "
                 "tools/profile/render.py) or set SIM2D_MAP\n";
    return 2;
  }
  nav_costmap::OccupancyGrid map;
  if (!nav_costmap::loadMapYaml(cfg.map_yaml, map, err)) { std::cerr << "[sim2d] " << err << "\n"; return 2; }
  std::cout << "[sim2d] " << cfg_path << ": map " << cfg.map_yaml << " (" << map.width << "x" << map.height << "), start ("
            << cfg.start.x << ", " << cfg.start.y << ", " << cfg.start.yaw * 180 / M_PI << " deg), "
            << cfg.clear_polygons.size() << " clear polygons, " << cfg.clear_discs.size() << " clear discs, " << cfg.boxes.size() << " boxes" << std::endl;
  if (cfg.actuator.active()) {
    const auto& a = cfg.actuator;
    std::cout << "[sim2d] actuator: latency " << a.latency_s << " s, start delay " << a.start_delay_s << " s, accel " << a.accel
              << ", decel " << a.decel << ", steer rate " << a.steer_rate << " rad/s" << (a.steer_zero_at_stop ? " (0 at stop)" : "")
              << ", v gain " << a.v_gain << std::endl;
  }
  if (cfg.pose_error.active()) {
    const auto& e = cfg.pose_error;
    std::cout << "[sim2d] pose error: white " << e.white_xy << " m / " << e.white_yaw << " rad, drift " << e.drift_xy << " m / "
              << e.drift_yaw << " rad, tau " << e.tau_s << " s, seed " << e.seed << std::endl;
  }
  if (!cfg.self_points.points.empty())
    std::cout << "[sim2d] self points: " << cfg.self_points.points.size() << " body points in the scan, dropout "
              << cfg.self_points.dropout << std::endl;
  if (cfg.scan_sensor.enabled) {
    const auto& m = cfg.scan_sensor;
    std::cout << "[sim2d] scan_sensor: mount (" << m.mount[0] << ", " << m.mount[1] << ", " << m.mount[2] * 180 / M_PI
              << " deg), " << m.n << " rays, " << m.range_min << "-" << m.range_max << " m, every " << m.period_ticks
              << " ticks, noise " << m.noise_sigma << " m" << std::endl;
  }
  if (cfg.odom.enabled)
    std::cout << "[sim2d] odom: w_gain " << cfg.odom.w_gain << ", sigma v " << cfg.odom.sigma_v << " m/s, w "
              << cfg.odom.sigma_w << " rad/s, seed " << cfg.odom.seed << std::endl;
  if (!cfg.scan.self_filter.empty())
    std::cout << "[sim2d] scan self-filter: polygon of " << cfg.scan.self_filter.size() << " vertices" << std::endl;
  Sim2D sim(cfg, map);
  WheelOdom wheel(cfg.odom);
  double odom_last_t = -1;
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[sim2d] no dora context\n"; return 1; }
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  unsigned long seq = 0, bad = 0; int last_coll = 0;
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
      if (id == "cmd_vel" && len > 0) {
        const json j = json::parse(data, data + len);
        sim.setCmd(t, j.at("linear").at("x").get<double>(), j.at("angular").at("z").get<double>());
      } else if (id == "tick") {
        sim.step(t);
        const auto truth = sim.pose();
        const auto p = sim.measuredPose();  // == truth without pose_error
        ++seq;
        send(ctx, "map_base", json{{"header", {{"timestamp", t}, {"seq", seq}, {"frame_id", "map"}, {"child_frame_id", "base_footprint"}}},
                                   {"pose", {{"position", {{"x", p.x}, {"y", p.y}, {"z", 0.0}}},
                                             {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", std::sin(p.yaw / 2)}, {"w", std::cos(p.yaw / 2)}}}}},
                                   {"twist", {{"linear", {{"x", sim.v()}, {"y", 0.0}, {"z", 0.0}}}, {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", sim.w()}}}}}}.dump());
        if (seq % 2 == 0) send(ctx, "scan", nav_costmap::serializeScan(sim.scan(t)));
        if (cfg.scan_sensor.enabled && seq % static_cast<unsigned long>(cfg.scan_sensor.period_ticks) == 0) {
          const double scan_time = cfg.scan_sensor.period_ticks * cfg.dt;   // the stamp: the instant every ray is cast
          send(ctx, "scan_sensor", serializeScanSensor(sim.scanSensor(monoNow(), scan_time)));
        }
        if (cfg.odom.enabled) {
          wheel.step(odom_last_t < 0 ? 0.0 : t - odom_last_t, sim.v(), sim.w());
          odom_last_t = t;
          const auto o = wheel.pose();
          send(ctx, "odom", json{{"header", {{"timestamp", t}, {"seq", seq}, {"frame_id", "wheel_odom"},
                                             {"child_frame_id", "wheel_base_footprint"}, {"stamp_mono", monoNow()}}},
                                 {"pose", {{"position", {{"x", o.x}, {"y", o.y}, {"z", 0.0}}},
                                           {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", std::sin(o.yaw / 2)}, {"w", std::cos(o.yaw / 2)}}}}},
                                 {"twist", {{"linear", {{"x", wheel.v()}, {"y", 0.0}, {"z", 0.0}}},
                                            {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", wheel.w()}}}}}}.dump());
        }
        send(ctx, "sim_state", json{{"timestamp", t}, {"x", truth.x}, {"y", truth.y}, {"yaw", truth.yaw}, {"v", sim.v()}, {"w", sim.w()},
                                    {"collisions", sim.collisions()}, {"clearance", sim.clearance()}, {"min_clearance", sim.minClearance()}}.dump());
        if (sim.collisions() != last_coll) {
          last_coll = sim.collisions();
          std::cout << "[sim2d] COLLISION at (" << truth.x << ", " << truth.y << "), total steps in collision " << last_coll << std::endl;
        }
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[sim2d] bad '" << id << "' message: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  return 0;
}
