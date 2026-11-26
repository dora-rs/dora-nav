// tracer_dora_node (Plan 7 M5): AgileX Tracer (Mini) chassis over CAN, not armed at power-up (design §4.5).
//   argv[1]: JSON parameters (default <module>/config/tracer_agilex_default.json, robot-neutral: no port / caps, the
//            code defaults then; the robot's file is rendered by tools/profile, apps/<robot>/gen/chassis.json):
//            port, cmd_timeout_s, stop_hold_s, max_v, max_w,
//            min_battery_v, base_silent_s, link_fresh_s, can_mode_grace_s
//   inputs : cmd_vel {"linear":{"x"},"angular":{"z"}} (cmd_gate), arm {"arm":bool}, estop {"estop":bool},
//            tick (dora/timer/millis/20)
//   outputs: odom  Odometry JSON, frame wheel_odom -> wheel_base_footprint (integrated base speeds), every tick
//            state {"timestamp","mode","armed","estop","reason","control_mode","vehicle_state","error_code","battery_v"}
//                  every 0.2 s and on change
// Times: this node's monotonic clock. InputClosed / NodeFailed (an upstream node -- nav_command or cmd_gate -- died):
// stop if armed. On Stop, SIGTERM or SIGINT: if armed, zeros for stop_hold_s, then standby, then exit.
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

extern "C" {
#include "node_api.h"
}

#include "tracer_core.h"
#include "estop_message.h"
#include "ugv_can_bus.h"

using namespace tracer_dora;
using nlohmann::json;

namespace {
std::atomic<bool> g_signal{false};
void onSignal(int) { g_signal = true; }
void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0) std::cerr << "[tracer_dora] failed to send " << id << "\n";
}
double wall() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg = argc > 1 ? argv[1] : std::string(TRACER_DORA_DIR) + "/config/tracer_agilex_default.json";
  TracerParams p;
  try {
    std::ifstream f(cfg);
    if (!f) throw std::runtime_error("cannot open");
    json j; f >> j;
    p.port = j.value("port", p.port); p.cmd_timeout_s = j.value("cmd_timeout_s", p.cmd_timeout_s);
    p.stop_hold_s = j.value("stop_hold_s", p.stop_hold_s); p.max_v = j.value("max_v", p.max_v); p.max_w = j.value("max_w", p.max_w);
    p.min_battery_v = j.value("min_battery_v", p.min_battery_v); p.base_silent_s = j.value("base_silent_s", p.base_silent_s);
    p.link_fresh_s = j.value("link_fresh_s", p.link_fresh_s); p.can_mode_grace_s = j.value("can_mode_grace_s", p.can_mode_grace_s);
  } catch (const std::exception& e) {
    std::cerr << "[tracer_dora] bad parameters " << cfg << ": " << e.what() << "\n";
    return 2;
  }
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  UgvCanBus bus(t0);
  if (!bus.connect(p.port)) { std::cerr << "[tracer_dora] cannot open CAN port " << p.port << "\n"; return 2; }
  std::cout << "[tracer_dora] " << cfg << ": port " << p.port << ", caps " << p.max_v << " m/s / " << p.max_w
            << " rad/s, cmd timeout " << p.cmd_timeout_s << " s; DISARMED (listening only)" << std::endl;
  TracerCore core(bus, p);
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[tracer_dora] no dora context\n"; return 1; }
  std::signal(SIGTERM, onSignal); std::signal(SIGINT, onSignal);  // checked every event (the 20 ms tick)
  std::string last_state; double last_state_t = -1e9; unsigned long seq = 0, bad = 0;
  while (!g_signal) {
    void* ev = dora_next_event(ctx);
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) { free_dora_event(ev); break; }
    if (ty == DoraEventType_InputClosed || ty == DoraEventType_Unknown) {  // Unknown includes NodeFailed in dora 1.1
      std::cerr << "[tracer_dora] an input closed or an upstream node failed: stopping if armed" << std::endl;
      core.onUpstreamLost(now());
      free_dora_event(ev); continue;
    }
    if (ty != DoraEventType_Input) { free_dora_event(ev); continue; }
    char* id_ptr; size_t id_len; read_dora_input_id(ev, &id_ptr, &id_len);
    const std::string id(id_ptr, id_len);
    char* data; size_t len; read_dora_input_data(ev, &data, &len);
    const double t = now();
    try {
      if (id == "tick") {
        const auto k = core.tick(t);
        const double yaw = k.odom_yaw;
        send(ctx, "odom", json{{"header", {{"timestamp", t}, {"seq", ++seq}, {"frame_id", "wheel_odom"}, {"child_frame_id", "wheel_base_footprint"}}},
                               {"pose", {{"position", {{"x", k.odom_x}, {"y", k.odom_y}, {"z", 0.0}}},
                                         {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", std::sin(yaw / 2)}, {"w", std::cos(yaw / 2)}}}}},
                               {"twist", {{"linear", {{"x", k.base.v}, {"y", 0.0}, {"z", 0.0}}}, {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", k.base.w}}}}}}.dump());
        const std::string st = k.mode + "|" + k.reason + "|" + std::to_string(k.base.control_mode) + "|" + std::to_string(k.base.error_code) + (k.estop ? "|e" : "");
        if (st != last_state || t - last_state_t >= 0.2) {
          send(ctx, "state", json{{"timestamp", wall()}, {"mode", k.mode}, {"armed", k.armed}, {"estop", k.estop}, {"reason", k.reason},
                                  {"control_mode", k.base.control_mode}, {"vehicle_state", k.base.vehicle_state},
                                  {"error_code", k.base.error_code}, {"battery_v", k.base.battery_v}}.dump());
          if (st != last_state) std::cout << "[tracer_dora] " << k.mode << " (" << k.reason << "), control_mode " << k.base.control_mode
                                          << ", error 0x" << std::hex << k.base.error_code << std::dec << ", battery " << k.base.battery_v << " V" << std::endl;
          last_state = st; last_state_t = t;
        }
      } else if (id == "estop") {  // a malformed or empty estop message is an e-stop (docs/CHASSIS_CONTRACT.md)
        bool well_formed = true;
        const bool on = estopFromMessage(data, len, &well_formed);
        if (!well_formed && bad++ % 100 == 0) std::cerr << "[tracer_dora] malformed 'estop' message: taken as an e-stop\n";
        core.onEstop(t, on);
      } else if (len > 0) {
        const json j = json::parse(data, data + len);
        if (id == "cmd_vel") core.onCmd(t, j.at("linear").at("x").get<double>(), j.at("angular").at("z").get<double>());
        else if (id == "arm") core.onArm(t, j.at("arm").get<bool>());
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[tracer_dora] bad '" << id << "' message: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  // Stop / signal / stream end: if armed, the normal way out (zeros for stop_hold_s, then standby), ticked here.
  core.requestShutdown(now());
  const double t_end = now() + p.stop_hold_s + 0.3;
  for (auto k = core.tick(now()); k.mode == "stopping" && now() < t_end; k = core.tick(now()))
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  core.shutdown(now());  // no-op when disarmed; otherwise zeros + standby at once
  std::cout << "[tracer_dora] stopped" << (g_signal ? " (signal)" : "") << std::endl;
  free_dora_context(ctx);
  return 0;
}
