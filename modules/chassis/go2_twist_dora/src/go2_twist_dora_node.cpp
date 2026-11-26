// go2_twist_dora_node: Unitree Go2 chassis node (docs/CHASSIS_CONTRACT.md), used as a differential robot. rclcpp runs
// inside this process (RosSportLink) and talks to the Go2's sport service directly: /api/sport/request (Move 1008,
// StopMove 1003), /lf/sportmodestate, /lf/lowstate, /wirelesscontroller. Not armed at start.
//   argv[1]: JSON config, rendered by tools/profile from config/go2_twist_default.json + the profile's chassis.params
//            + max_v / max_w from kinematics (apps/<robot>/gen/chassis.json). Every key is required:
//            dds_domain, cyclonedds_config (the link: a relative path is taken from the repository root this node was
//            built from), cmd_timeout_s (<= 0.5), stop_hold_s, max_v, max_w, link_fresh_s, base_silent_s,
//            min_battery_soc, rc_deadzone, rc_hold_s, rc_stop_ticks, walk_modes, walk_error_codes. Keys starting
//            with _ are comments.
//   inputs : cmd_vel {"linear":{"x"},"angular":{"z"}} (cmd_gate), arm {"arm":bool}, estop {"estop":bool},
//            tick (dora/timer/millis/20)
//   outputs: odom  frame go2_odom -> go2_base_footprint from /lf/sportmodestate (position, IMU quaternion, velocity,
//                  yaw_speed; NOT validated as odometry), every tick while the reports are fresh
//            state {"timestamp","mode","armed","estop","reason","error_code","go2_error_code","go2_mode","gait_type",
//                   "body_height","soc","feedback_age_s","rc_active","link"} every 0.1 s and on change.
//                  error_code is 0 when the Go2 reports a walkable state (go2_error_code is its raw state code, 100 =
//                  can walk), else go2_error_code, or -1 without fresh reports.
// Times: this node's monotonic clock. InputClosed / NodeFailed (an upstream node died): stop if armed. On Stop,
// SIGTERM or SIGINT: if armed, StopMove for stop_hold_s, then the ROS side is shut down, then exit. At start, once
// the Go2 reports fresh, walkable and the remote is idle: StopMove for stop_hold_s while still disarmed (a restart
// after a crash or kill: the predecessor's last Move may still run). Go2Core holds the rules (go2_core.h).
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

extern "C" {
#include "node_api.h"
}

#include "go2_core.h"
#include "estop_message.h"
#include "ros_sport_link.h"

using namespace go2_twist;
using nlohmann::json;

namespace {
std::atomic<bool> g_signal{false};
void onSignal(int) { g_signal = true; }
void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0) std::cerr << "[go2_twist] failed to send " << id << "\n";
}
double wall() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }

struct Config {
  Go2Params p;
  int dds_domain = -1;
  std::string cyclonedds_config;
};

double num(const json& j, const char* k) {
  if (!j.contains(k) || !j.at(k).is_number()) throw std::runtime_error(std::string(k) + ": missing or not a number");
  return j.at(k).get<double>();
}

Config loadConfig(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open");
  json j; f >> j;
  static const std::set<std::string> known = {"dds_domain", "cyclonedds_config", "cmd_timeout_s", "stop_hold_s", "max_v",
                                              "max_w", "link_fresh_s", "base_silent_s", "min_battery_soc", "rc_deadzone",
                                              "rc_hold_s", "rc_stop_ticks", "walk_modes", "walk_error_codes"};
  for (auto it = j.begin(); it != j.end(); ++it)
    if (it.key().rfind("_", 0) != 0 && !known.count(it.key())) throw std::runtime_error(it.key() + ": unknown key");
  Config c;
  if (!j.contains("dds_domain") || !j.at("dds_domain").is_number_integer()) throw std::runtime_error("dds_domain: missing or not an integer");
  c.dds_domain = j.at("dds_domain").get<int>();
  if (c.dds_domain < 0 || c.dds_domain > 232) throw std::runtime_error("dds_domain: not in 0..232");
  if (!j.contains("cyclonedds_config") || !j.at("cyclonedds_config").is_string()) throw std::runtime_error("cyclonedds_config: missing or not a string");
  c.cyclonedds_config = j.at("cyclonedds_config").get<std::string>();
  if (c.cyclonedds_config.empty()) throw std::runtime_error("cyclonedds_config: empty");
  if (c.cyclonedds_config[0] != '/') c.cyclonedds_config = std::string(GO2_TWIST_REPO_DIR) + "/" + c.cyclonedds_config;
  if (!std::ifstream(c.cyclonedds_config)) throw std::runtime_error("cyclonedds_config: cannot read " + c.cyclonedds_config);
  Go2Params& p = c.p;
  p.cmd_timeout_s = num(j, "cmd_timeout_s"); p.stop_hold_s = num(j, "stop_hold_s");
  p.max_v = num(j, "max_v"); p.max_w = num(j, "max_w");
  p.link_fresh_s = num(j, "link_fresh_s"); p.base_silent_s = num(j, "base_silent_s");
  p.min_battery_soc = static_cast<int>(num(j, "min_battery_soc"));
  p.rc_deadzone = num(j, "rc_deadzone"); p.rc_hold_s = num(j, "rc_hold_s");
  if (!j.contains("rc_stop_ticks") || !j.at("rc_stop_ticks").is_number_integer()) throw std::runtime_error("rc_stop_ticks: missing or not an integer");
  p.rc_stop_ticks = j.at("rc_stop_ticks").get<int>();
  for (const char* k : {"walk_modes", "walk_error_codes"})
    if (!j.contains(k) || !j.at(k).is_array() || j.at(k).empty()) throw std::runtime_error(std::string(k) + ": missing or not a non-empty list");
  p.walk_modes = j.at("walk_modes").get<std::vector<int>>();
  p.walk_error_codes = j.at("walk_error_codes").get<std::vector<long>>();
  // the contract: a command timeout of at most 0.5 s, chassis-side events detected within 1.0 s
  if (!(p.cmd_timeout_s > 0 && p.cmd_timeout_s <= 0.5)) throw std::runtime_error("cmd_timeout_s: not in (0, 0.5]");
  if (!(p.max_v > 0) || !(p.max_w > 0)) throw std::runtime_error("max_v / max_w: must be > 0");
  if (!(p.stop_hold_s > 0)) throw std::runtime_error("stop_hold_s: must be > 0");
  if (!(p.link_fresh_s > 0 && p.link_fresh_s <= p.base_silent_s && p.base_silent_s <= 0.9))
    throw std::runtime_error("link_fresh_s / base_silent_s: need 0 < link_fresh_s <= base_silent_s <= 0.9");
  if (!(p.rc_hold_s > 0 && p.rc_hold_s <= 0.9) || !(p.rc_deadzone >= 0)) throw std::runtime_error("rc_hold_s / rc_deadzone: out of range");
  if (p.rc_stop_ticks < 1 || p.rc_stop_ticks > 50) throw std::runtime_error("rc_stop_ticks: not in 1..50");
  return c;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "[go2_twist] usage: go2_twist_dora_node <chassis.json> (rendered by tools/profile; the default file "
                 "has no link and no speed caps)\n";
    return 2;
  }
  const std::string cfg = argv[1];
  Config c;
  try {
    c = loadConfig(cfg);
  } catch (const std::exception& e) {
    std::cerr << "[go2_twist] bad parameters " << cfg << ": " << e.what() << "\n";
    return 2;
  }
  RosSportLink::prepareEnvironment(c.cyclonedds_config);  // before any thread exists
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  const Go2Params& p = c.p;
  std::cout << "[go2_twist] " << cfg << ": DDS domain " << c.dds_domain << ", " << c.cyclonedds_config << ", caps "
            << p.max_v << " m/s / " << p.max_w << " rad/s, cmd timeout " << p.cmd_timeout_s
            << " s; DISARMED (listening only)" << std::endl;
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[go2_twist] no dora context\n"; return 1; }
  std::signal(SIGTERM, onSignal); std::signal(SIGINT, onSignal);  // checked every event (the 20 ms tick)
  RosSportLink link(t0);
  link.start(c.dds_domain);
  Go2Core core(link, p);
  std::string last_state; double last_state_t = -1e9; unsigned long seq = 0, bad = 0;
  while (!g_signal) {
    void* ev = dora_next_event(ctx);
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) { free_dora_event(ev); break; }
    if (ty == DoraEventType_InputClosed || ty == DoraEventType_Unknown) {  // Unknown includes NodeFailed in dora 1.1
      std::cerr << "[go2_twist] an input closed or an upstream node failed: stopping if armed" << std::endl;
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
        const Feedback& fb = k.fb;
        if (k.fresh) {
          const double* q = fb.quat_wxyz;
          send(ctx, "odom", json{{"header", {{"timestamp", t}, {"seq", ++seq}, {"frame_id", "go2_odom"}, {"child_frame_id", "go2_base_footprint"}}},
                                 {"pose", {{"position", {{"x", fb.position[0]}, {"y", fb.position[1]}, {"z", 0.0}}},
                                           {"orientation", {{"x", q[1]}, {"y", q[2]}, {"z", q[3]}, {"w", q[0]}}}}},
                                 {"twist", {{"linear", {{"x", fb.velocity[0]}, {"y", fb.velocity[1]}, {"z", 0.0}}},
                                            {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", fb.yaw_speed}}}}}}.dump());
        }
        const bool have = fb.sport_t >= 0;
        const long error_code = !k.fresh ? -1 : (k.walkable ? 0 : static_cast<long>(fb.error_code));
        const std::string link_state = !link.error().empty() ? "error" : (link.up() ? "up" : "starting");
        const std::string st = k.mode + "|" + k.reason + (k.estop ? "|e" : "") + (k.fresh ? "|f" : "") + (k.walkable ? "|w" : "") +
                               (k.rc_active ? "|rc" : "") + "|" + std::to_string(fb.error_code) + "|" + link_state;
        if (st != last_state || t - last_state_t >= 0.1) {
          json s{{"timestamp", wall()}, {"mode", k.mode}, {"armed", k.armed}, {"estop", k.estop}, {"reason", k.reason},
                 {"error_code", error_code}, {"go2_error_code", have ? json(fb.error_code) : json(nullptr)},
                 {"go2_mode", have ? json(fb.mode) : json(nullptr)}, {"gait_type", have ? json(fb.gait_type) : json(nullptr)},
                 {"body_height", have ? json(fb.body_height) : json(nullptr)}, {"soc", fb.low_t >= 0 ? json(fb.soc) : json(nullptr)},
                 {"feedback_age_s", have ? json(std::round(k.feedback_age_s * 1000) / 1000) : json(nullptr)},
                 {"rc_active", k.rc_active}, {"link", link_state}};
          send(ctx, "state", s.dump());
          if (st != last_state)
            std::cout << "[go2_twist] " << k.mode << " (" << k.reason << "), reports " << (k.fresh ? "fresh" : "stale")
                      << ", go2 error_code " << (have ? std::to_string(fb.error_code) : "-")
                      << ", soc " << (fb.low_t >= 0 ? std::to_string(fb.soc) : "-") << (k.rc_active ? ", remote in use" : "")
                      << ", link " << link_state << std::endl;
          last_state = st; last_state_t = t;
        }
      } else if (id == "estop") {  // a malformed or empty estop message is an e-stop (docs/CHASSIS_CONTRACT.md)
        bool well_formed = true;
        const bool on = estopFromMessage(data, len, &well_formed);
        if (!well_formed && bad++ % 100 == 0) std::cerr << "[go2_twist] malformed 'estop' message: taken as an e-stop\n";
        core.onEstop(t, on);
      } else if (len > 0) {
        const json j = json::parse(data, data + len);
        if (id == "cmd_vel") core.onCmd(t, j.at("linear").at("x").get<double>(), j.at("angular").at("z").get<double>());
        else if (id == "arm") core.onArm(t, j.at("arm").get<bool>());
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[go2_twist] bad '" << id << "' message: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  // Stop / signal / stream end: if armed, the normal way out (StopMove for stop_hold_s), ticked here; then StopMove
  // at once if anything is left, and only then the ROS side goes down (stop() lingers so the requests leave).
  core.requestShutdown(now());
  const double t_end = now() + p.stop_hold_s + 0.3;
  for (auto k = core.tick(now()); k.mode == "stopping" && now() < t_end; k = core.tick(now()))
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  core.shutdown(now());  // no-op when disarmed
  link.stop(0.05);
  std::cout << "[go2_twist] stopped" << (g_signal ? " (signal)" : "") << ", " << link.dropped()
            << " request(s) dropped before the ROS side was up" << std::endl;
  free_dora_context(ctx);
  return 0;
}
