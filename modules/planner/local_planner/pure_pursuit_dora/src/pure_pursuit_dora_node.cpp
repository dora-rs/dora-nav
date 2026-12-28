#include <dora_nav/source_dora.hpp>
// pure_pursuit_dora_node: path-following controller (Regulated Pure Pursuit behaviour, rpp_controller.h) that also owns
// the goal lifecycle (goal_status) like Nav2's controller_server.
//   argv[1]: JSON parameters (default <module>/config/pure_pursuit_default.json, the original node's numbers; a
//            robot's file is rendered over it by tools/profile, apps/<robot>/gen/pure_pursuit.json)
//   inputs : goal {"id"?,"x","y","yaw"?}, path (astar_planner / hybrid_astar: poses {"x","y","dir"?}, dir -1 = reverse,
//            used with allow_reversing), pose (pose_fuser map_base / hdl pose JSON; twist.linear.x
//            when present is the measured speed), cancel {"reason"?,"goal_id"?} (cmd_gate; with goal_id: only that goal or its resends), scan (LaserScan binary, base frame),
//            tick (timer, 50 ms); legacy: timer (= tick), Odometry (twist.linear.x)
//   v2 modes also require plan_status. timed_v2 uses trajectory, smooth_status and timing_status instead of
//   path. When require_loc_status is enabled, wire the same HDL loc_status and pose pair as the planner.
//   outputs: cmd_vel {"linear":{"x"},"angular":{"z"}} every tick (zeros when idle / stopped),
//            goal_status {"timestamp","id","state":"ACTIVE"|"SUCCEEDED"|"ABORTED"|"CANCELED","reason"} on changes,
//            replan {"timestamp","goal_id","seq","reason":"cusp"|"final_heading"} (Ackermann, only with replan_at_cusp
//            or final_heading_replans: tools/profile wires it to the Hybrid-A* planner's replan input; the answer is
//            the path carrying "replan_seq": seq),
//            phase {"timestamp","goal_id","phase"} (only with publish_phase: the controller's phase -- follow,
//            cusp_stop, replan_wait, collision_stop, ... -- when it changes during a goal; nav_logger records it)
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>

#include <nlohmann/json.hpp>

#include <dora_nav/dora_c_api.hpp>

#include "rpp_controller.h"
#include "execution_pose.h"

using namespace pure_pursuit;
using nlohmann::json;

namespace {
void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0) std::cerr << "[pure_pursuit] failed to send " << id << "\n";
}
double wall() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg = argc > 1 ? argv[1] : std::string(PURE_PURSUIT_DIR) + "/config/pure_pursuit_default.json";
  ControllerParams p; std::string err;
  if (!loadControllerParams(cfg, p, err)) { std::cerr << "[pure_pursuit] " << err << "\n"; return 2; }
  std::cout << "[pure_pursuit] " << cfg << ": " << p.desired_linear_vel << " m/s, goal " << p.xy_goal_tolerance << " m / "
            << p.yaw_goal_tolerance << " rad, collision checks " << (p.use_collision_detection ? "on" : "off")
            << (p.allow_reversing ? ", reversing <= " + std::to_string(p.max_reverse_vel) + " m/s, curvature <= " +
                                        std::to_string(p.max_curvature) + " 1/m"
                                  : std::string()) << std::endl;
  RppController ctl(p);
  const bool v2 = p.plan_input != "legacy";
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[pure_pursuit] no dora context\n"; return 1; }
  auto source_bootstrap=dora_nav::source::bootstrap_dora_from_env(ctx);
  auto source_context=source_bootstrap?std::optional(source_bootstrap->take_context()):dora_nav::source::source_context_from_env();
  std::optional<ExecutionPoseCache> source_pose;
  if(source_context)source_pose.emplace(source_context->policy);
  const auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  std::optional<nav_costmap::Pose2D> pose;
  double v_meas = 0, pose_t = 0;
  json pose_source;
  unsigned long bad = 0, goals = 0;
  std::string last_why;
  while (true) {
    void* ev = dora_nav::source::next_source_event(ctx,source_bootstrap.get());
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) { free_dora_event(ev); break; }
    if (ty != DoraEventType_Input) {
      free_dora_event(ev);
      if (v2 && (ty == DoraEventType_InputClosed || ty == DoraEventType_Error)) {
        send(ctx, "cmd_vel", R"({"linear":{"x":0,"y":0,"z":0},"angular":{"x":0,"y":0,"z":0}})");
        break;
      }
      continue;
    }
    char* id_ptr; size_t id_len; read_dora_input_id(ev, &id_ptr, &id_len);
    const std::string id(id_ptr, id_len);
    char* data; size_t len; read_dora_input_data(ev, &data, &len);
    const double t = now();
    const bool plan_port = id == "path" || id == "trajectory" || id == "plan_status" ||
                           id == "loc_status" || id == "smooth_status" || id == "timing_status";
    try {
      if(source_pose&&len==0&&(id=="pose"||id=="initialpose"))source_pose->invalidate("empty_input");
      if (v2 && plan_port) {
        const size_t limit = id == "trajectory" ? 32u << 20 : 8u << 20;
        if (!len || std::memchr(data, 0, len)) throw std::invalid_argument("empty or truncated plan input");
        ctl.onPlan(t, id, dora_nav::source::parse_json_strict({data, len}, limit));
      } else if (v2 && !len && (id == "pose" || id == "initialpose" || id == "goal" || id == "cancel")) {
        throw std::invalid_argument("empty control input");
      } else if (id == "tick" || id == "timer") {
        RppController::Output o;
        if(source_pose&&!ctl.executionContext().empty())o=updateScoped(ctl,*source_pose,t,dora_nav::source::clock_ns(CLOCK_MONOTONIC));
        else if (pose) o = ctl.update(t, *pose, v_meas, pose_t);
        json velocity={{"linear", {{"x", o.v}, {"y", 0.0}, {"z", 0.0}}}, {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", o.w}}}};
        if (!o.execution.empty()) velocity["execution"]=o.execution;
        send(ctx,"cmd_vel",velocity.dump());
        if (o.replan) {
          json replan={{"timestamp", wall()}, {"goal_id", o.replan->goal_id}, {"seq", o.replan->seq}, {"reason", o.replan->reason}};
          if(!o.execution.empty())replan["execution"]=o.execution;
          send(ctx, "replan", replan.dump());
          std::cout << "[pure_pursuit] replan " << o.replan->seq << " (" << o.replan->reason << ") for goal "
                    << o.replan->goal_id << std::endl;
        }
        for (const auto& e : o.events) {
          json status={{"timestamp", wall()}, {"id", e.id}, {"state", e.state}, {"reason", e.reason}};
          if (!e.execution.empty()) status["execution"]=e.execution;
          if(!e.arrival.is_null()){status["arrival"]=e.arrival;status["result"]=e.result;}
          if(!source_pose && e.state=="SUCCEEDED" && !e.execution.empty() && !e.result.is_null() && !pose_source.is_null()) {
            auto result=e.result;
            result["final_pose"]["source_id"]=pose_source["source_id"];
            result["final_pose"]["source_timestamp"]=pose_source["source_timestamp"];
            timespec decision{};
            if(clock_gettime(CLOCK_MONOTONIC,&decision)==0) {
              result["completed_at"]={{"value_ns",std::to_string(uint64_t(decision.tv_sec)*1000000000ULL+uint64_t(decision.tv_nsec))},
                {"clock_domain",e.execution["boot_id"]},{"uncertainty_ns","0"}};
              status["result"]=result;
            }
          }
          send(ctx,"goal_status",status.dump());
          std::cout << "[pure_pursuit] goal " << e.id << " " << e.state << (e.reason.empty() ? "" : " (" + e.reason + ")") << std::endl;
        }
        if (o.why != last_why && ctl.active()) {
          std::cout << "[pure_pursuit] " << o.why << std::endl;
          if (p.publish_phase)
            send(ctx, "phase", json{{"timestamp", wall()}, {"goal_id", ctl.goalId()}, {"phase", o.why}}.dump());
        }
        last_why = o.why;
      } else if (id == "scan") {
        nav_costmap::LaserScan s;
        if (nav_costmap::parseScan(reinterpret_cast<const uint8_t*>(data), len, s)) ctl.onScan(t, s);
      } else if (len > 0) {
        const json j = (source_pose || v2)?dora_nav::source::parse_json_strict(std::string_view(data,len)):json::parse(data, data + len);
        if (v2 && id == "initialpose") { ctl.loseLocalization(); pose.reset(); }
        if(id=="initialpose"&&source_pose){source_pose->onExecutionReset(dora_nav::source::parse_reset_ref(j.at("reset_ref")));}
        else if (id == "pose") {
          if (v2 && (!dora_nav::source::finite_pose(j) || !j.value("valid", true) ||
                     j.value("status", "CORRECTED") != "CORRECTED" ||
                     j.at("header").value("validity", "ok") != "ok" ||
                     j.at("header").value("frame_id", "map") != "map"))
            throw std::invalid_argument("invalid control pose");
          if (p.require_loc_status && !ctl.acceptPose(j.at("header"))) {
            free_dora_event(ev);
            continue;
          }
          if(source_pose)source_pose->observe(j,dora_nav::source::clock_ns(CLOCK_MONOTONIC));
          const auto& q = j.at("pose").at("orientation");
          const double qx = q.at("x"), qy = q.at("y"), qz = q.at("z"), qw = q.at("w");
          pose = nav_costmap::Pose2D{j["pose"]["position"].at("x").get<double>(), j["pose"]["position"].at("y").get<double>(),
                                     std::atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))};
          pose_t = t;
          pose_source=json();
          if(j.contains("source_id") && j.contains("source_timestamp") && j.value("frame",std::string())=="map")
            pose_source={{"source_id",j["source_id"]},{"source_timestamp",j["source_timestamp"]}};
          if (j.contains("twist")) v_meas = j["twist"]["linear"].value("x", v_meas);
        } else if (id == "Odometry") {
          v_meas = j.at("twist").at("linear").at("x").get<double>();
        } else if (id == "goal") {
          const std::string gid = j.contains("id") && j["id"].is_string() ? j["id"].get<std::string>() : "g" + std::to_string(++goals);
          std::optional<double> yaw;
          if (j.contains("yaw") && j["yaw"].is_number()) yaw = j["yaw"].get<double>();
          ctl.setGoal(t, gid, j.at("x").get<double>(), j.at("y").get<double>(), yaw, j.value("execution",json()));
        } else if (id == "path") {
          if (j.contains("interface_version") && j.at("interface_version") != 1) {
            // A path-only consumer cannot observe a v2 failure.
            ctl.cancel(t, "requires_plan_status", ctl.goalId(), ctl.executionContext());
            throw std::invalid_argument("configure plan_input and wire plan_status for A* v2");
          }
          std::vector<std::array<double, 2>> poses;
          std::vector<int> dirs;  // optional per pose (hybrid_astar: -1 reverse); none = forward (astar_planner)
          for (const auto& q : j.value("poses", json::array())) {
            poses.push_back({q.at("x").get<double>(), q.at("y").get<double>()});
            dirs.push_back(q.contains("dir") && q["dir"].is_number() && q["dir"].get<double>() < 0 ? -1 : 1);
          }
          const std::string gid = j.contains("goal_id") ? j["goal_id"].get<std::string>() : ctl.goalId();
          const int rseq = j.contains("replan_seq") && j["replan_seq"].is_number_integer() ? j["replan_seq"].get<int>() : -1;
          const bool active_before=ctl.active();
          ctl.setPath(t, gid, poses, j.value("error", false), j.value("reason", std::string()), dirs, rseq, j.value("execution",json()));
          if(std::getenv("NAV_TEST_TRACE_PATH"))dora_nav::runtime_test::runtime_trace({{"kind","path_disposition"},{"wire",std::string(data,len)},{"goal_id",gid},{"execution",j.value("execution",json())},{"active_before",active_before},{"active_after",ctl.active()}},dora_nav::source::clock_ns(CLOCK_MONOTONIC));
        } else if (id == "cancel") {
          ctl.cancel(t, j.value("reason", std::string("cancel")), j.contains("goal_id") && j["goal_id"].is_string() ? j["goal_id"].get<std::string>() : std::string(), j.value("execution",json()));
        }
      }
    } catch (const std::exception& e) {
      if (v2 && (plan_port || id == "pose" || id == "initialpose" || id == "goal" || id == "cancel")) {
        if (id == "loc_status" || id == "pose" || id == "initialpose") ctl.loseLocalization();
        else ctl.invalidatePlan();
        if (id == "pose" || id == "initialpose") pose.reset();
      }
      if(source_pose&&(id=="pose"||id=="initialpose"))source_pose->invalidate("malformed_input");
      if (bad++ % 100 == 0) std::cerr << "[pure_pursuit] bad '" << id << "' message: " << e.what() << "\n";
    }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  return 0;
}
