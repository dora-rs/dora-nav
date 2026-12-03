// goal_resume_dora_node (Plan 7 M4): the entry point for navigation goals. Every goal is forwarded (id / source filled
// in); a user goal that the gate cancelled during a localization loss is sent again once loc_refine is TRACKING and
// loc_trust has been ok for settle_s (at most max_resumes times). Times are this node's monotonic clock at receipt.
//   argv[1]: JSON parameters (default <module>/config/goal_resume_default.json; the robot's file is rendered by
//            tools/profile, apps/<robot>/gen/goal_resume.json)
//   inputs : goal {"id"?,"source"?:"user"|"bridge","x","y","yaw"?}, goal_status {"id","state",...} (controller),
//            trust {"status":0|2,...} (loc_trust_dora), refine_state {"state",...} (loc_refine_dora; first word),
//            gate_cancel {"timestamp","reason","goal_id"?} (cmd_gate cancel; Plan 7 M5b: a reason other than loc_lost --
//            disarm, estop, chassis:<r>, user -- forgets the goal, so re-arming does not resume it; a user cancel
//            naming another goal does not), tick (dora/timer/millis/100)
//   output : goal {"id","source","x","y","yaw"?} -- forwarded goals and resends (source "resume", id "<id>-r<n>")
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include <nlohmann/json.hpp>

extern "C" {
#include "node_api.h"
}

#include "resume_node_core.h"

using namespace goal_resume_dora;
using nlohmann::json;

namespace {
void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0)
    std::cerr << "[goal_resume_dora] failed to send " << id << "\n";
}
std::string goalJson(const Goal& g) {
  json j = {{"id", g.id}, {"source", g.source}, {"x", g.x}, {"y", g.y}};
  if (!g.frame.empty()) j["frame"]=g.frame;
  if (!g.execution.empty()) j["execution"]=g.execution;
  if (g.has_yaw) j["yaw"] = g.yaw;
  return j.dump();
}
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg = argc > 1 ? argv[1] : std::string(GOAL_RESUME_DORA_DIR) + "/config/goal_resume_default.json";
  std::ifstream f(cfg);
  json j;
  try { if (!f) throw std::runtime_error("missing"); f >> j; } catch (const std::exception&) {
    std::cerr << "[goal_resume_dora] cannot read parameters " << cfg << "\n";
    return 2;
  }
  ResumeParams p;
  p.max_resumes = j.value("max_resumes", p.max_resumes); p.settle_s = j.value("settle_s", p.settle_s);
  p.min_loss_s = j.value("min_loss_s", p.min_loss_s); p.pending_timeout_s = j.value("pending_timeout_s", p.pending_timeout_s);
  const double trust_stale_s = j.value("trust_stale_s", 1.0);
  std::cout << "[goal_resume_dora] " << cfg << ": max_resumes " << p.max_resumes << ", settle " << p.settle_s
            << " s, min_loss " << p.min_loss_s << " s, pending_timeout " << p.pending_timeout_s << " s, trust_stale "
            << trust_stale_s << " s" << std::endl;
  ResumeNodeCore core(p, trust_stale_s);
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[goal_resume_dora] no dora context\n"; return 1; }
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  std::string last_decision; unsigned long bad = 0;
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
        if (auto g = core.tick(t)) {
          send(ctx, "goal", goalJson(*g));
          std::cout << "[goal_resume_dora] relocalized -- resuming goal " << g->id << " (" << g->x << ", " << g->y << ")" << std::endl;
        }
      } else if (len > 0) {
        const json m = json::parse(data, data + len);
        if (id == "goal") {
          Goal g;
          g.x = m.at("x").get<double>(); g.y = m.at("y").get<double>();
          g.has_yaw = m.contains("yaw") && m["yaw"].is_number();
          if (g.has_yaw) g.yaw = m["yaw"].get<double>();
          if (m.contains("id") && m["id"].is_string()) g.id = m["id"].get<std::string>();
          if (m.contains("source") && m["source"].is_string()) g.source = m["source"].get<std::string>();
          g.frame=m.value("frame",std::string());g.execution=m.value("execution",json());
          const Goal fwd = core.on_goal_msg(t, g);
          send(ctx, "goal", goalJson(fwd));
          std::cout << "[goal_resume_dora] goal " << fwd.id << " from " << fwd.source << std::endl;
        } else if (id == "goal_status") {
          core.on_goal_status(t, m.at("id").get<std::string>(), m.at("state").get<std::string>());
        } else if (id == "trust") {
          core.on_trust(t, m.at("status").get<int>());
        } else if (id == "gate_cancel") {
          core.on_gate_cancel(t, m.value("reason", std::string()),
                              m.contains("goal_id") && m["goal_id"].is_string() ? m["goal_id"].get<std::string>() : std::string());
        } else if (id == "refine_state") {
          std::istringstream ss(m.at("state").get<std::string>()); std::string w; ss >> w;
          core.on_refine_state(t, w);
        }
      }
      if (core.logic().last_decision() != last_decision) {
        last_decision = core.logic().last_decision();
        std::cout << "[goal_resume_dora] " << last_decision << std::endl;
      }
    } catch (const std::exception& e) {
      if (bad++ % 100 == 0) std::cerr << "[goal_resume_dora] bad '" << id << "' message: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  return 0;
}
