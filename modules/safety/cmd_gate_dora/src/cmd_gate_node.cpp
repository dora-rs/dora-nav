// cmd_gate_dora_node (Plan 7 M4): the last stage before the chassis. Zero velocity unless armed, no e-stop, a fresh
// trusted localization status and a fresh command; caps 0.2 m/s / 0.6 rad/s with no reversing (Tracer config); cancels
// the goal once after 2 s of continuous localization loss, and (Plan 7 M5b) once on every armed -> disarmed transition.
// Times are this node's monotonic clock at receipt (the ROS node used its receive time too); the timer keeps judging
// when every input has stopped.
//   argv[1]: JSON parameters (default <module>/config/cmd_gate_default.json, robot-neutral: no speed caps; the
//            robot's file is rendered by tools/profile, apps/<robot>/gen/cmd_gate.json);
//            chassis_arm_grace_s (default 0.5)
//   inputs : cmd_vel {"linear":{"x"},"angular":{"z"}} (controller), status {"status":0|2,...} (loc_trust_dora),
//            estop {"estop":bool} (level: true holds until false; also disarms), arm {"arm":bool},
//            chassis (optional) {"armed":bool,"reason",...} (tracer_dora_node state: not armed once
//            chassis_arm_grace_s after arming -> the gate disarms too), tick (dora/timer/millis/50)
//   outputs: cmd_vel (every tick, zeros included), state {"timestamp","reason","armed","estop"} (on change + every 1 s),
//            cancel {"timestamp","reason"}: "loc_lost" (once per loss episode), "disarm" / "estop" /
//                   "chassis:<chassis reason>" (once per armed -> disarmed transition)
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>

#include <nlohmann/json.hpp>

extern "C" {
#include "node_api.h"
}

#include "gate_node_core.h"

using namespace cmd_gate_dora;
using nlohmann::json;

namespace {
bool loadParams(const std::string& path, GateParams& p, double& chassis_arm_grace_s) {
  std::ifstream f(path);
  if (!f) return false;
  json j;
  try { f >> j; } catch (const std::exception&) { return false; }
  p.stale_cmd_s = j.value("stale_cmd_s", p.stale_cmd_s);
  p.stale_status_s = j.value("stale_status_s", p.stale_status_s);
  p.cancel_after_s = j.value("cancel_after_s", p.cancel_after_s);
  chassis_arm_grace_s = j.value("chassis_arm_grace_s", chassis_arm_grace_s);
  for (const char* k : {"max_vx", "max_wz"}) {
    std::optional<double>& cap = std::strcmp(k, "max_vx") == 0 ? p.max_vx : p.max_wz;
    if (j.contains(k) && j[k].is_number() && j[k].get<double>() > 0) cap = j[k].get<double>();
  }
  if (j.contains("min_vx") && j["min_vx"].is_number() && j["min_vx"].get<double>() <= 0) p.min_vx = j["min_vx"].get<double>();
  return true;
}

double wall() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0)
    std::cerr << "[cmd_gate_dora] failed to send " << id << "\n";
}
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg = argc > 1 ? argv[1] : std::string(CMD_GATE_DORA_DIR) + "/config/cmd_gate_default.json";
  GateParams params;
  double chassis_arm_grace_s = 0.5;
  if (!loadParams(cfg, params, chassis_arm_grace_s)) {
    std::cerr << "[cmd_gate_dora] cannot read parameters " << cfg << "\n";
    return 2;
  }
  std::cout << "[cmd_gate_dora] " << cfg << ": stale_cmd " << params.stale_cmd_s << " s, stale_status "
            << params.stale_status_s << " s, cancel_after " << params.cancel_after_s << " s, max_vx "
            << (params.max_vx ? std::to_string(*params.max_vx) : "off") << ", min_vx "
            << (params.min_vx ? std::to_string(*params.min_vx) : "off") << ", max_wz "
            << (params.max_wz ? std::to_string(*params.max_wz) : "off") << "; starts DISARMED" << std::endl;
  GateNodeCore core(params, chassis_arm_grace_s);
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[cmd_gate_dora] no dora context\n"; return 1; }
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  std::string last_state; double last_state_t = -1e9; unsigned long bad = 0;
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
      if (id == "tick") {
        const auto k = core.tick(t);
        send(ctx, "cmd_vel", json{{"linear", {{"x", k.cmd.vx}, {"y", k.cmd.vy}, {"z", 0.0}}},
                                  {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", k.cmd.wz}}}}.dump());
        const std::string st = k.reason + (k.armed ? "|a" : "|d") + (k.estop ? "|e" : "");
        if (st != last_state || t - last_state_t >= 1.0) {
          send(ctx, "state", json{{"timestamp", wall()}, {"reason", k.reason}, {"armed", k.armed}, {"estop", k.estop}}.dump());
          if (st != last_state) std::cout << "[cmd_gate_dora] " << k.reason << (k.armed ? " (armed)" : " (disarmed)") << std::endl;
          last_state = st; last_state_t = t;
        }
        if (k.cancel) {
          send(ctx, "cancel", json{{"timestamp", wall()}, {"reason", k.cancel_reason}}.dump());
          if (k.cancel_reason == "loc_lost")
            std::cout << "[cmd_gate_dora] localization lost for " << params.cancel_after_s << " s: goal cancelled" << std::endl;
          else
            std::cout << "[cmd_gate_dora] disarmed (" << k.cancel_reason << "): goal cancelled" << std::endl;
        }
      } else if (len > 0) {
        const json j = json::parse(data, data + len);
        if (id == "cmd_vel") {
          core.on_cmd(t, j.at("linear").at("x").get<double>(), j.at("angular").at("z").get<double>());
        } else if (id == "status") {
          core.on_status(t, j.at("status").get<int>());
        } else if (id == "estop") {
          core.on_estop(t, j.at("estop").get<bool>());
        } else if (id == "arm") {
          core.on_arm(t, j.at("arm").get<bool>());
        } else if (id == "chassis") {
          core.on_chassis(t, j.at("armed").get<bool>(), j.value("reason", std::string()));
        }
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[cmd_gate_dora] bad '" << id << "' message: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  return 0;
}
