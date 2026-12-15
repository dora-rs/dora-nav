#include <dora_nav/source_dora.hpp>
// loc_trust_dora_node (Plan 7 M3): one trust status for the map localization (LocTrust) with Super-LIO health
// (LioHealth), hdl_localization's pose fields mapped by HdlSignals. Every time is a data stamp; one status per odom.
//   argv[1]: JSON parameters (default <module>/config/loc_trust_default.json; the robot's file is rendered by
//            tools/profile, apps/<robot>/gen/loc_trust.json): "trust", "lio_health", "hdl"
//   inputs : initialpose (loc_refine_dora), manual_initialpose (nav_command), odom (super_lio_dora, odom->base), cloud (any point cloud:
//            only its stamp, scan freshness), map_pose (hdl pose JSON), map_odom (pose_fuser)
//   output : status  {"timestamp","status":0|2,"reason","lio":{"status","reason"}}, re-judged on every input at
//            the data clock (newest stamp), at most every 0.05 s; nothing at all when every input stops -- the consumer
//            must time the status out (cmd_gate, Plan 7 M4)
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>

#include <dora_nav/dora_c_api.hpp>

#include "trust_node_core.h"
#include <dora_nav/source_packet.hpp>
#include <dora_nav/runtime_test_hook.hpp>

using namespace loc_trust_dora;
using nlohmann::json;

namespace {
template <typename T>
void get(const json& j, const char* k, T& v) { if (j.contains(k)) v = j[k].get<T>(); }

bool loadParams(const std::string& path, TrustParams& tp, LioParams& lp, HdlSignalParams& hp) {
  std::ifstream f(path);
  if (!f) return false;
  json j;
  try { f >> j; } catch (const std::exception&) { return false; }
  const json t = j.value("trust", json::object()), l = j.value("lio_health", json::object()), h = j.value("hdl", json::object());
  get(t, "max_std_xy", tp.max_std_xy); get(t, "max_std_yaw_deg", tp.max_std_yaw_deg); get(t, "min_match_ratio", tp.min_match_ratio);
  get(t, "max_jump_m", tp.max_jump_m); get(t, "max_jump_deg", tp.max_jump_deg); get(t, "jump_window_s", tp.jump_window_s);
  get(t, "recover_s", tp.recover_s); get(t, "stale_s", tp.stale_s); get(t, "settle_m", tp.settle_m);
  get(t, "settle_deg", tp.settle_deg); get(t, "settle_window_s", tp.settle_window_s); get(t, "median_n", tp.median_n);
  get(t, "max_jump_deg_rotating", tp.max_jump_deg_rotating); get(t, "rotating_rate_deg", tp.rotating_rate_deg);
  get(l, "stale_s", lp.stale_s); get(l, "max_jump_m", lp.max_jump_m); get(l, "max_jump_deg", lp.max_jump_deg);
  get(l, "recover_s", lp.recover_s); get(l, "require_scan", lp.require_scan); get(l, "scan_stale_s", lp.scan_stale_s);
  get(h, "max_fitness", hp.max_fitness); get(h, "match_window_n", hp.match_window_n);
  return true;
}

bool pose2(const json& j, double& t, Pose2& p) {
  t = j.at("header").at("timestamp").get<double>();
  const auto& o = j.at("pose").at("orientation");
  const double qx = o.at("x"), qy = o.at("y"), qz = o.at("z"), qw = o.at("w");
  p = {j.at("pose").at("position").at("x").get<double>(), j.at("pose").at("position").at("y").get<double>(),
       std::atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))};
  return std::isfinite(t);
}

void send(void* ctx, const char* id, const std::string& s) {
  const uint64_t at = dora_nav::source::clock_ns(CLOCK_MONOTONIC);  // publish witness (test traces only)
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0)
    std::cerr << "[loc_trust_dora] failed to send " << id << "\n";
  else
    dora_nav::runtime_test::trace_send(id, s, at);
}
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg = argc > 1 ? argv[1] : std::string(LOC_TRUST_DORA_DIR) + "/config/loc_trust_default.json";
  TrustParams tp; LioParams lp; HdlSignalParams hp;
  if (!loadParams(cfg, tp, lp, hp)) { std::cerr << "[loc_trust_dora] cannot read parameters from " << cfg << "\n"; return 2; }
  std::cout << "[loc_trust_dora] parameters " << cfg << " | max_std_xy " << tp.max_std_xy << " max_std_yaw_deg "
            << tp.max_std_yaw_deg << " min_match_ratio " << tp.min_match_ratio << " max_fitness " << hp.max_fitness
            << " require_scan " << lp.require_scan << std::endl;
  void* ctx = init_dora_context_from_env();
  if (ctx == nullptr) { std::cerr << "[loc_trust_dora] failed to init dora context\n"; return 1; }
  TrustNodeCore core(tp, lp, hp);
  auto source_bootstrap=dora_nav::source::bootstrap_dora_from_env(ctx);
  const auto source=source_bootstrap?std::optional(source_bootstrap->take_context()):dora_nav::source::source_context_from_env();
  if(source){if(!source->tick_timeout_ns)throw std::invalid_argument("trust execution requires ticks");core.configureSource(*source);}
  uint64_t last_execution_seq=0;
  auto send_execution=[&] {
    auto basis=core.executionStatus(dora_nav::source::clock_ns(CLOCK_MONOTONIC),source->policy);
    if(basis.seq==last_execution_seq)return;
    auto diagnostic=core.poll(0);
    json value={{"timestamp",diagnostic?diagnostic->t:0.},{"status",diagnostic?diagnostic->status:2},
      {"reason",diagnostic?diagnostic->reason:"uninitialized"},{"lio",{{"status",diagnostic?diagnostic->lio_status:2},{"reason",diagnostic?diagnostic->lio_reason:"uninitialized"}}}};
    dora_nav::source::attach_basis(value,basis);send(ctx,"status",value.dump());last_execution_seq=basis.seq;
  };
  std::string last;
  size_t bad = 0;
  while (true) {
    void* event = dora_nav::source::next_source_event(ctx,source_bootstrap.get());
    if (event == nullptr) break;
    const auto type = read_dora_event_type(event);
    if (type == DoraEventType_Stop) { free_dora_event(event); break; }
    if (type == DoraEventType_Input) {
      char* id_ptr; size_t id_len; char* data; size_t len;
      read_dora_input_id(event, &id_ptr, &id_len);
      read_dora_input_data(event, &data, &len);
      const std::string id(id_ptr, id_len);
      if(source) {
        dora_nav::runtime_test::pause_once(id,dora_nav::source::source_now(),source->output.simulated);
        const std::string slot=id=="map_pose"?"correction":id=="map_odom"?"transform":id=="cloud_execution"?"cloud":id;
        try {
          if(id=="tick")core.onTick(dora_nav::source::clock_ns(CLOCK_MONOTONIC));
          else if(id=="cloud_execution") {
            auto packet=dora_nav::source::unwrap_cloud(std::string_view(data,len),64*1024*1024);
            if(packet.raw_format!="XYZI"||packet.frame!="base_footprint")throw std::invalid_argument("trust cloud format/frame");
            double t=0;std::memcpy(&t,packet.raw.data(),8);core.onCloud(t,packet.basis);
          } else if(id=="cloud") { /* Raw cloud cannot renew the execution input. */ }
          else {
            auto value=dora_nav::source::parse_json_strict(std::string_view(data,len));
            if(id=="initialpose"||id=="manual_initialpose") {
              if(!dora_nav::source::finite_pose(value)||value.at("header").at("frame_id")!="map")throw std::invalid_argument("reset pose");
              core.onExecutionReset(dora_nav::source::parse_reset_ref(value.at("reset_ref")));
            } else if(id=="odom"||id=="map_pose"||id=="map_odom") {
              auto basis=dora_nav::source::parse_basis(value.at("basis"));
              const std::string frame=id=="odom"?"odom":"map";
              if(value.at("frame")!=frame||value.at("header").at("frame_id")!=frame||!dora_nav::source::finite_pose(value)||
                 value.at("source_id")!=basis.source_id||dora_nav::source::boolean(value.at("valid"))!=basis.valid||
                 dora_nav::source::boolean(value.at("simulated"))!=basis.simulated||
                 value.at("source_timestamp")!=(basis.source_timestamp?dora_nav::source::encode_time(*basis.source_timestamp):json(nullptr)))throw std::invalid_argument("trust pose provenance");
              double t=0;Pose2 p;if(!pose2(value,t,p))throw std::invalid_argument("trust pose timestamp");
              if(id=="odom")core.onOdom(t,p,basis);
              else if(id=="map_odom")core.onMapOdom(t,p,basis);
              else {
                std::optional<double> fitness;if(value.contains("fitness")&&value.at("fitness").is_number())fitness=value.at("fitness").get<double>();
                core.onMapPose(t,value.at("status").get<std::string>(),fitness,value.at("std_xy").get<double>(),value.at("std_yaw_deg").get<double>(),basis);
              }
            }
          }
        }catch(const std::exception&){core.rejectSourcePacket(slot,std::string_view(data,len));}
        send_execution();free_dora_event(event);continue;
      }
      try {
        if (id == "cloud") {
          double t = 0;
          if (len >= 8) { std::memcpy(&t, data, 8); core.onCloud(t); }   // XYZI: the first f64 is the stamp
        } else {
          const json j = json::parse(std::string(data, len));
          double t; Pose2 p;
          if (id == "initialpose" || id == "manual_initialpose") {   // manual: nav_command (a dora input has one source)
            core.onInitialPose(j.at("header").at("timestamp").get<double>(),
                               id=="manual_initialpose"?std::nullopt:dora_nav::OdomSession::parse(j),id=="manual_initialpose");
            std::cout << "[loc_trust_dora] initial pose from " << j.value("source", std::string("?")) << std::endl;
          } else if (id == "odom" && pose2(j, t, p)) {
            core.onOdom(t, p, {}, dora_nav::OdomSession::parse(j));
          } else if (id == "map_pose") {
            std::optional<double> fit;
            if (j.contains("fitness") && j["fitness"].is_number()) fit = j["fitness"].get<double>();
            core.onMapPose(j.at("header").at("timestamp").get<double>(), j.value("status", std::string("CORRECTED")), fit,
                           j.value("std_xy", 0.0), j.value("std_yaw_deg", 0.0));
          } else if (id == "map_odom" && pose2(j, t, p)) {
            core.onMapOdom(t, p, {}, dora_nav::OdomSession::parse(j));
          }
        }
        if (const auto s = core.poll()) {   // re-judged on every input at the data clock (final review I4)
          json out = {{"timestamp", s->t}, {"status", s->status}, {"reason", s->reason},
                            {"lio", {{"status", s->lio_status}, {"reason", s->lio_reason}}}};
          if(core.odomSession())out["odom_session"]=*core.odomSession();
          send(ctx, "status", out.dump());
          if (s->reason != last) { std::cout << "[loc_trust_dora] " << s->reason << " @" << std::fixed << s->t << std::endl; last = s->reason; }
        }
      } catch (const std::exception& e) {
        if (bad++ % 100 == 0) std::cerr << "[loc_trust_dora] bad " << id << " input: " << e.what() << "\n";
      }
    }
    free_dora_event(event);
  }
  std::cout << "[loc_trust_dora] stop | restarts " << core.restarts() << std::endl;
  free_dora_context(ctx);
  return 0;
}
