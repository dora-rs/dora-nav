// cmd_gate_dora_node (Plan 7 M4): the last stage before the chassis. Zero velocity unless armed, no e-stop, a fresh
// trusted localization status and a fresh command; caps the speeds from its config (rendered from the robot's
// kinematics; reversing only with min_vx); cancels the goal once after 2 s of continuous localization loss, and
// (Plan 7 M5b) once on every armed -> disarmed transition.
// Times are this node's monotonic clock at receipt (the ROS node used its receive time too); the timer keeps judging
// when every input has stopped.
//   argv[1]: JSON parameters (default <module>/config/cmd_gate_default.json, robot-neutral: no speed caps; the
//            robot's file is rendered by tools/profile, apps/<robot>/gen/cmd_gate.json);
//            chassis_arm_grace_s (default 0.5); max_vy (>= 0, default 0: the output's vy is always 0)
//   inputs : cmd_vel {"linear":{"x","y"?},"angular":{"z"}} (controller; y capped by max_vy, default 0 = forced to 0), status {"status":0|2,...} (loc_trust_dora),
//            estop {"estop":bool} (level: true holds until false; also disarms), arm {"arm":bool},
//            chassis (optional) {"armed":bool,"reason",...} (the chassis driver's state, docs/CHASSIS_CONTRACT.md:
//            not armed once chassis_arm_grace_s after arming -> the gate disarms too), tick (dora/timer/millis/50),
//            cancel_request (optional) {"reason"?,"goal_id"?} (nav_command, docs/NAV_API.md): cancel the goal while
//            armed, reason "user", goal_id passed on; the gate stays armed
//   outputs: cmd_vel (every tick, zeros included), state {"timestamp","reason","armed","estop"} (on change + every 1 s),
//            cancel {"timestamp","reason"}: "loc_lost" (once per loss episode), "disarm" / "estop" /
//                   "chassis:<chassis reason>" (once per armed -> disarmed transition), "user" (a cancel_request;
//                   with its "goal_id" when it named one: the consumers then cancel only that goal or its resends)
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <time.h>

#include <nlohmann/json.hpp>

#include "dora_nav/source_dora.hpp"

#include "gate_node_core.h"

using namespace cmd_gate_dora;
using nlohmann::json;

namespace {
bool loadParams(const std::string& path, GateParams& p, double& chassis_arm_grace_s,json& execution_config) {
  std::ifstream f(path);
  if (!f) return false;
  json j;
  try { f >> j; } catch (const std::exception&) { return false; }
  execution_config=j.value("execution",json());
  p.stale_cmd_s = j.value("stale_cmd_s", p.stale_cmd_s);
  p.stale_status_s = j.value("stale_status_s", p.stale_status_s);
  p.cancel_after_s = j.value("cancel_after_s", p.cancel_after_s);
  chassis_arm_grace_s = j.value("chassis_arm_grace_s", chassis_arm_grace_s);
  for (const char* k : {"max_vx", "max_wz"}) {
    std::optional<double>& cap = std::strcmp(k, "max_vx") == 0 ? p.max_vx : p.max_wz;
    if (j.contains(k) && j[k].is_number() && j[k].get<double>() > 0) cap = j[k].get<double>();
  }
  if (j.contains("min_vx") && j["min_vx"].is_number() && j["min_vx"].get<double>() <= 0) p.min_vx = j["min_vx"].get<double>();
  if (j.contains("max_vy")) {           // absent: 0 (vy forced to 0); a bad value is a config error, not a silent 0
    if (!j["max_vy"].is_number() || j["max_vy"].get<double>() < 0) {
      std::cerr << "[cmd_gate_dora] " << path << ": max_vy must be a number >= 0\n";
      return false;
    }
    p.max_vy = j["max_vy"].get<double>();
  }
  return true;
}

double wall() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void send(void* ctx, const char* id, const std::string& s) {
  if(std::getenv("NAV_TEST_TRACE_PATH") && std::string(id)=="state")
    dora_nav::runtime_test::runtime_trace({{"kind","gate_state"},{"payload",json::parse(s)}},dora_nav::source::clock_ns(CLOCK_MONOTONIC));
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0) {
    std::cerr << "[cmd_gate_dora] failed to send " << id << "\n";
    return;
  }
  if(std::getenv("NAV_TEST_TRACE_PATH") && std::strcmp(id,"cmd_vel")==0 &&
     s.find("\"kind\":\"motion\"")!=std::string::npos)
    dora_nav::runtime_test::runtime_trace({{"kind","gate_motion_sent"},{"payload",json::parse(s)}},dora_nav::source::clock_ns(CLOCK_MONOTONIC));
}
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg = argc > 1 ? argv[1] : std::string(CMD_GATE_DORA_DIR) + "/config/cmd_gate_default.json";
  GateParams params;
  json execution_config;
  double chassis_arm_grace_s = 0.5;
  if (!loadParams(cfg, params, chassis_arm_grace_s,execution_config)) {
    std::cerr << "[cmd_gate_dora] cannot read parameters " << cfg << "\n";
    return 2;
  }
  std::cout << startupLine(cfg, params) << std::endl;
  GateNodeCore core(params, chassis_arm_grace_s);
  const bool v2=execution_config.is_object()&&execution_config.value("protocol",std::string())=="nav-exec/2";
  if(!execution_config.is_null()&&!v2) {
    std::ifstream boot_file("/proc/sys/kernel/random/boot_id");std::string boot;std::getline(boot_file,boot);
    if(boot.empty()||(execution_config.contains("boot_id")&&execution_config["boot_id"]!=boot)) {
      std::cerr<<"[cmd_gate_dora] execution boot identity unavailable/mismatched\n";return 2;
    }
    execution_config["boot_id"]=boot;
    try{core.enable_execution(execution_config);}catch(const std::exception& e){std::cerr<<"[cmd_gate_dora] invalid execution configuration: "<<e.what()<<"\n";return 2;}
  }
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[cmd_gate_dora] no dora context\n"; return 1; }
  std::unique_ptr<dora_nav::source::SourceBootstrap> bootstrap;
  try {
    bootstrap=dora_nav::source::bootstrap_dora_from_env(ctx);
    if(v2){
      if(!bootstrap)throw std::invalid_argument("/2 requires source startup binding");
      auto context=bootstrap->take_context();auto&b=execution_config["binding"];
      b["boot_id"]=context.output.boot_id;b["gate_instance"]=context.output.source_instance;
      const auto backend=execution_config.at("backend_source").get<std::string>();
      const auto driver=execution_config.at("driver_source").get<std::string>();
      b["backend_instance"]=bootstrap->roster().at(backend);b["graph_id"]=b["backend_instance"];
      b["driver_instance"]=bootstrap->roster().at(driver);
      execution_config["source_policy"]["bindings"]=context.policy.bindings;
      for(auto role:{"system","linear_motion","yaw_motion"}){
        auto&source=execution_config["window"]["sources"][role];source["source_instance"]=bootstrap->roster().at(source.at("source_id").get<std::string>());
      }
      core.enable_execution_v2(execution_config,context.output.source_instance);
    }
  }catch(const std::exception&e){std::cerr<<"[cmd_gate_dora] startup: "<<e.what()<<"\n";free_dora_context(ctx);return 2;}
  auto flush=[&]{auto actions=core.take_execution_actions();for(const auto&j:actions.driver_commands)send(ctx,"cmd_vel",j.dump());for(const auto&j:actions.relay_replies)send(ctx,"execution_reply",j.dump());for(const auto&j:actions.cancels)send(ctx,"cancel",j.dump());};
  const double state_period_s=v2?double(dora_nav::execution::uint64(execution_config.at("state_period_ns")))*1e-9:1.;
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  std::string last_state; double last_state_t = -1e9; unsigned long bad = 0;
  while (true) {
    void* ev = dora_nav::source::next_source_event(ctx,bootstrap.get());
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) { free_dora_event(ev); break; }
    if (ty != DoraEventType_Input) { free_dora_event(ev); continue; }
    char* id_ptr; size_t id_len; read_dora_input_id(ev, &id_ptr, &id_len);
    const std::string id(id_ptr, id_len);
    char* data; size_t len; read_dora_input_data(ev, &data, &len);
    const double t = now();
    timespec before{},boot{},mono{};if(clock_gettime(CLOCK_MONOTONIC,&before)!=0 || clock_gettime(CLOCK_BOOTTIME,&boot)!=0 || clock_gettime(CLOCK_MONOTONIC,&mono)!=0){free_dora_event(ev);break;}
    const uint64_t mono_ns=uint64_t(mono.tv_sec)*1000000000ULL+uint64_t(mono.tv_nsec);
    core.observe_execution_clocks(uint64_t(before.tv_sec)*1000000000ULL+uint64_t(before.tv_nsec),
      uint64_t(boot.tv_sec)*1000000000ULL+uint64_t(boot.tv_nsec),mono_ns);
    try {
      if (id == "tick") {
        const auto k = core.tick(t,mono_ns);
        if(!v2)send(ctx, "cmd_vel", json{{"linear", {{"x", k.cmd.vx}, {"y", k.cmd.vy}, {"z", 0.0}}},
                                  {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", k.cmd.wz}}}}.dump());
        const std::string st = k.reason + (k.armed ? "|a" : "|d") + (k.estop ? "|e" : "")+core.execution_state().dump();
        if (st != last_state || t - last_state_t >= state_period_s) {
          json state={{"timestamp", wall()}, {"reason", k.reason}, {"armed", k.armed}, {"estop", k.estop}};
          if(!core.execution_state().is_null())state["execution"]=core.execution_state();
          send(ctx,"state",state.dump());
          if (st != last_state) std::cout << "[cmd_gate_dora] " << k.reason << (k.armed ? " (armed)" : " (disarmed)") << std::endl;
          last_state = st; last_state_t = t;
        }
        if (k.cancel) {
          json c{{"timestamp", wall()}, {"reason", k.cancel_reason}};
          if (!k.cancel_goal_id.empty()) c["goal_id"] = k.cancel_goal_id;
          if (!k.cancel_execution.empty()) c["execution"]=k.cancel_execution;
          send(ctx, "cancel", c.dump());
          if (k.cancel_reason == "loc_lost")
            std::cout << "[cmd_gate_dora] localization lost for " << params.cancel_after_s << " s: goal cancelled" << std::endl;
          else
            std::cout << "[cmd_gate_dora] " << (k.cancel_reason == "user" ? "user cancel" + (k.cancel_goal_id.empty() ? std::string() : " of " + k.cancel_goal_id) : "disarmed (" + k.cancel_reason + ")") << ": goal cancelled" << std::endl;
        }
      } else if(v2){core.on_execution_raw(id,std::string(data,len),t,mono_ns);
      } else if (len > 0) {
        const json j = json::parse(data, data + len);
        if (id == "cmd_vel") {
          const auto& lin = j.at("linear");
          core.on_cmd(t, lin.at("x").get<double>(), lin.value("y", 0.0), j.at("angular").at("z").get<double>(),j.value("execution",json()));
        } else if (id == "status") {
          core.on_execution_localization(j,mono_ns);
          core.on_status(t, j.at("status").get<int>());
        } else if (id == "estop") {
          core.on_estop(t, j.at("estop").get<bool>(),mono_ns);
        } else if (id == "arm") {
          core.on_arm(t, j.at("arm").get<bool>(),mono_ns);
        } else if (id == "chassis") {
          core.on_execution_feedback(j,mono_ns);
          core.on_chassis(t, j.at("armed").get<bool>(), j.value("reason", std::string()));
        } else if (id == "execution_control") {
          send(ctx,"execution_reply",core.on_execution(t,mono_ns,j).dump());
        } else if (id == "cancel_request") {
          core.on_cancel_request(t, j.contains("goal_id") && j["goal_id"].is_string() ? j["goal_id"].get<std::string>() : std::string(), j.value("execution",json()));
        }
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[cmd_gate_dora] bad '" << id << "' message: " << e.what() << "\n";
    }
    flush();
    free_dora_event(ev);
  }
  if(v2){core.stop_execution_v2("node_stopped",dora_nav::source::source_now());flush();}
  free_dora_context(ctx);
  return 0;
}
