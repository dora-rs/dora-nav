// @DRIVER@_node -- the @DRIVER@ chassis adapter as a dora node (Dora Nav docs/CHASSIS_CONTRACT.md), scaffolded by
// Dora Nav tools/conformance/new_kit.py. Complete as scaffolded: the contract logic is @DRIVER@_core, the protocol
// @DRIVER@_link; this file only moves events between dora, the core and the link.
//   argv[1]  JSON config (gen/chassis.json, rendered by Dora Nav's tools/profile from config/@DRIVER@_default.json,
//            the profile's chassis.params and kinematics)
//   inputs   cmd_vel {"linear":{"x"},"angular":{"z"}}, arm {"arm":bool}, estop {"estop":bool} (a malformed estop is an
//            e-stop), tick (dora/timer/millis/20): the link is polled, the core ticked, its Outs sent, state published
//   outputs  state (on every change and at least every 0.2 s)
// InputClosed / NodeFailed (dora 1.1 reports NodeFailed as Unknown): an upstream node is gone -> stop if armed. Stop,
// SIGTERM, SIGINT, end of stream: if armed, the stop sequence (zeros for stop_hold_s, then standby) ticked here.
#include <atomic>
#include <chrono>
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

#include "dora_nav/chassis_contract.hpp"
#include "@DRIVER@_core.h"
#include "@DRIVER@_link.h"

using namespace @NS@;
namespace contract = dora_nav::chassis;

namespace {
std::atomic<bool> g_signal{false};
void onSignal(int) { g_signal = true; }
double wall() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: @DRIVER@_node <config.json>\n";
    return 2;
  }
  Params p;
  try {
    std::ifstream f(argv[1]);
    if (!f) throw std::runtime_error("cannot open");
    nlohmann::json j;
    f >> j;
    p = paramsFromJson(j);
  } catch (const std::exception& e) {
    std::cerr << "[@DRIVER@] bad config " << argv[1] << ": " << e.what() << "\n";
    return 2;
  }
  Link link;
  std::string err;
  if (!link.open(p.port, &err)) {
    std::cerr << "[@DRIVER@] cannot open " << p.port << ": " << err << "\n";
    return 2;
  }
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  Core core(p);
  unsigned long send_failed = 0, bad = 0;
  auto send = [&](const std::vector<Out>& outs) {
    for (const auto& o : outs)
      if (!link.send(o) && (send_failed++ % 100) == 0)
        std::cerr << "[@DRIVER@] send to the base failed (" << send_failed << " so far)\n";
  };
  void* ctx = init_dora_context_from_env();
  if (!ctx) {
    std::cerr << "[@DRIVER@] no dora context\n";
    return 1;
  }
  std::signal(SIGTERM, onSignal);
  std::signal(SIGINT, onSignal);
  std::cout << "[@DRIVER@] " << argv[1] << ": port " << p.port << ", max_v " << p.max_v
            << " m/s, cmd timeout " << p.cmd_timeout_s << " s; DISARMED (listening only)" << std::endl;
  std::string why = "stream_end";
  while (!g_signal) {
    void* ev = dora_next_event(ctx);
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) {
      why = "stop";
      free_dora_event(ev);
      break;
    }
    const double t = now();
    if (ty == DoraEventType_InputClosed || ty == DoraEventType_Unknown) {
      core.onUpstreamLost(t);
      free_dora_event(ev);
      continue;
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
    if (id == "tick") {
      link.poll(core.base(), t);
      std::optional<nlohmann::json> state;
      send(core.tick(t, &state));
      if (state) {
        (*state)["timestamp"] = wall();
        const std::string s = state->dump();
        if (dora_send_output(ctx, "state", 5, s.data(), s.size()) != 0) std::cerr << "[@DRIVER@] state not sent\n";
      }
    } else if (id == "estop") {   // a malformed estop message is an e-stop (contract): never dropped
      bool well_formed = true;
      core.onEstop(t, contract::parseEstop(data, len, &well_formed));
      if (!well_formed && (bad++ % 100) == 0) std::cerr << "[@DRIVER@] malformed estop: taken as an e-stop\n";
    } else if (id == "cmd_vel") {
      if (const auto c = contract::parseCmdVel(data, len)) core.onCmdVel(t, c->v, c->w);
      else if ((bad++ % 100) == 0) std::cerr << "[@DRIVER@] malformed cmd_vel ignored\n";
    } else if (id == "arm") {
      if (const auto a = contract::parseArm(data, len)) send(core.onArm(t, *a));
      else if ((bad++ % 100) == 0) std::cerr << "[@DRIVER@] malformed arm ignored\n";
    }
    free_dora_event(ev);
  }
  if (g_signal) why = "signal";
  // The way out: the dataflow's ticks are gone, so the stop sequence is ticked here (at most stop_hold_s + 0.3 s),
  // then the last resort.
  if (core.onStop(now())) {
    const double t_end = now() + p.stop_hold_s + 0.3;
    while (core.mode() == "stopping" && now() < t_end) {
      const double t = now();
      link.poll(core.base(), t);
      send(core.tick(t, nullptr));
      if (core.mode() != "stopping") break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    send(core.finalOuts(now()));
  }
  std::cout << "[@DRIVER@] stopped (" << why << "), " << send_failed << " failed sends" << std::endl;
  link.close();
  free_dora_context(ctx);
  return 0;
}
