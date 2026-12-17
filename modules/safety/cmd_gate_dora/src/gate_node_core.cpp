#include "gate_node_core.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>

namespace cmd_gate_dora {

namespace {

bool parsePoint2D(const nlohmann::json& j, std::array<double, 2>& out,
                  const std::string& ctx, std::string& err) {
  if (!j.is_array() || j.size() != 2 || !j[0].is_number() || !j[1].is_number()) {
    err = ctx + " must be a [x, y] numeric pair";
    return false;
  }
  out = {j[0].get<double>(), j[1].get<double>()};
  return true;
}

bool parsePolygon(const nlohmann::json& j, std::vector<std::array<double, 2>>& out,
                  const std::string& ctx, std::string& err) {
  if (!j.is_array()) {
    err = ctx + " must be an array of [x, y] points";
    return false;
  }
  out.clear();
  out.reserve(j.size());
  for (size_t i = 0; i < j.size(); ++i) {
    std::array<double, 2> pt{};
    if (!parsePoint2D(j[i], pt, ctx + "[" + std::to_string(i) + "]", err)) return false;
    out.push_back(pt);
  }
  return true;
}

bool parseTwist3(const nlohmann::json& j, velocity_smoother::Twist2D& out,
                 const std::string& ctx, std::string& err) {
  if (!j.is_array() || j.size() != 3 || !j[0].is_number() || !j[1].is_number() || !j[2].is_number()) {
    err = ctx + " must be a [vx, vy, wz] numeric array";
    return false;
  }
  out = {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
  return true;
}

bool parseCollisionConfig(const nlohmann::json& cm,
                          collision_monitor::MonitorParams& out,
                          std::string& err) {
  if (!cm.is_object()) {
    err = "collision_monitor must be a JSON object";
    return false;
  }
  if (cm.contains("enabled")) {
    if (!cm["enabled"].is_boolean()) { err = "collision_monitor.enabled must be boolean"; return false; }
    out.enabled = cm["enabled"].get<bool>();
  }
  if (cm.contains("scan_timeout_s")) {
    if (!cm["scan_timeout_s"].is_number()) { err = "collision_monitor.scan_timeout_s must be number"; return false; }
    out.scan_timeout_s = cm["scan_timeout_s"].get<double>();
  }
  if (cm.contains("min_range_m")) {
    if (!cm["min_range_m"].is_number()) { err = "collision_monitor.min_range_m must be number"; return false; }
    out.min_range_m = cm["min_range_m"].get<double>();
  }
  if (cm.contains("max_range_m")) {
    if (!cm["max_range_m"].is_number()) { err = "collision_monitor.max_range_m must be number"; return false; }
    out.max_range_m = cm["max_range_m"].get<double>();
  }
  if (cm.contains("self_filter") && !cm["self_filter"].is_null()) {
    if (!parsePolygon(cm["self_filter"], out.self_filter, "collision_monitor.self_filter", err)) return false;
  }
  if (cm.contains("zones")) {
    if (!cm["zones"].is_array()) { err = "collision_monitor.zones must be an array"; return false; }
    out.zones.clear();
    for (size_t i = 0; i < cm["zones"].size(); ++i) {
      const auto& zj = cm["zones"][i];
      const std::string zctx = "collision_monitor.zones[" + std::to_string(i) + "]";
      if (!zj.is_object()) { err = zctx + " must be an object"; return false; }
      collision_monitor::ZoneConfig z;
      if (!zj.contains("name") || !zj["name"].is_string()) { err = zctx + ".name must be a string"; return false; }
      z.name = zj["name"].get<std::string>();
      if (!zj.contains("action") || !zj["action"].is_string()) { err = zctx + ".action must be a string"; return false; }
      const std::string act = zj["action"].get<std::string>();
      if (act == "stop") z.action = collision_monitor::ZoneAction::Stop;
      else if (act == "slowdown") z.action = collision_monitor::ZoneAction::Slowdown;
      else if (act == "approach") z.action = collision_monitor::ZoneAction::Approach;
      else { err = zctx + ".action must be 'stop', 'slowdown', or 'approach'"; return false; }

      if (zj.contains("shape")) {
        if (!zj["shape"].is_string()) { err = zctx + ".shape must be a string"; return false; }
        const std::string shp = zj["shape"].get<std::string>();
        if (shp == "polygon") z.shape = collision_monitor::ShapeType::Polygon;
        else if (shp == "circle") z.shape = collision_monitor::ShapeType::Circle;
        else { err = zctx + ".shape must be 'polygon' or 'circle'"; return false; }
      } else if (zj.contains("radius") && !zj.contains("polygon")) {
        z.shape = collision_monitor::ShapeType::Circle;
      } else {
        z.shape = collision_monitor::ShapeType::Polygon;
      }

      if (zj.contains("polygon") && !zj["polygon"].is_null()) {
        if (!parsePolygon(zj["polygon"], z.polygon, zctx + ".polygon", err)) return false;
      }
      if (zj.contains("radius")) {
        if (!zj["radius"].is_number()) { err = zctx + ".radius must be number"; return false; }
        z.radius = zj["radius"].get<double>();
      }
      if (zj.contains("min_points")) {
        if (!zj["min_points"].is_number_integer()) { err = zctx + ".min_points must be integer"; return false; }
        z.min_points = zj["min_points"].get<int>();
      }
      if (zj.contains("slowdown_ratio")) {
        if (!zj["slowdown_ratio"].is_number()) { err = zctx + ".slowdown_ratio must be number"; return false; }
        z.slowdown_ratio = zj["slowdown_ratio"].get<double>();
      }
      if (zj.contains("time_before_collision_s")) {
        if (!zj["time_before_collision_s"].is_number()) { err = zctx + ".time_before_collision_s must be number"; return false; }
        z.time_before_collision_s = zj["time_before_collision_s"].get<double>();
      }
      if (zj.contains("simulation_time_step_s")) {
        if (!zj["simulation_time_step_s"].is_number()) { err = zctx + ".simulation_time_step_s must be number"; return false; }
        z.simulation_time_step_s = zj["simulation_time_step_s"].get<double>();
      }
      out.zones.push_back(std::move(z));
    }
  }
  return collision_monitor::validateParams(out, err);
}

bool parseSmootherConfig(const nlohmann::json& vs, const GateParams& gp,
                         velocity_smoother::SmootherParams& out,
                         std::string& err) {
  if (!vs.is_object()) {
    err = "velocity_smoother must be a JSON object";
    return false;
  }
  if (gp.max_vx) out.max_velocity.vx = *gp.max_vx;
  out.max_velocity.vy = gp.max_vy;
  if (gp.max_wz) out.max_velocity.wz = *gp.max_wz;
  if (gp.min_vx) out.min_velocity.vx = *gp.min_vx;
  out.min_velocity.vy = -gp.max_vy;
  if (gp.max_wz) out.min_velocity.wz = -*gp.max_wz;

  if (vs.contains("enabled")) {
    if (!vs["enabled"].is_boolean()) { err = "velocity_smoother.enabled must be boolean"; return false; }
    out.enabled = vs["enabled"].get<bool>();
  }
  if (vs.contains("feedback")) {
    if (!vs["feedback"].is_string()) { err = "velocity_smoother.feedback must be string"; return false; }
    const std::string fb = vs["feedback"].get<std::string>();
    if (fb == "open_loop") out.feedback = velocity_smoother::FeedbackMode::OpenLoop;
    else if (fb == "closed_loop") out.feedback = velocity_smoother::FeedbackMode::ClosedLoop;
    else { err = "velocity_smoother.feedback must be 'open_loop' or 'closed_loop'"; return false; }
  }
  if (vs.contains("scale_velocities")) {
    if (!vs["scale_velocities"].is_boolean()) { err = "velocity_smoother.scale_velocities must be boolean"; return false; }
    out.scale_velocities = vs["scale_velocities"].get<bool>();
  }
  if (vs.contains("default_dt_s")) {
    if (!vs["default_dt_s"].is_number()) { err = "velocity_smoother.default_dt_s must be number"; return false; }
    out.default_dt_s = vs["default_dt_s"].get<double>();
  }
  if (vs.contains("max_dt_s")) {
    if (!vs["max_dt_s"].is_number()) { err = "velocity_smoother.max_dt_s must be number"; return false; }
    out.max_dt_s = vs["max_dt_s"].get<double>();
  }
  if (vs.contains("max_velocity")) {
    if (!parseTwist3(vs["max_velocity"], out.max_velocity, "velocity_smoother.max_velocity", err)) return false;
  }
  if (vs.contains("min_velocity")) {
    if (!parseTwist3(vs["min_velocity"], out.min_velocity, "velocity_smoother.min_velocity", err)) return false;
  }
  if (vs.contains("max_accel")) {
    if (!parseTwist3(vs["max_accel"], out.max_accel, "velocity_smoother.max_accel", err)) return false;
  }
  if (vs.contains("max_decel")) {
    if (!parseTwist3(vs["max_decel"], out.max_decel, "velocity_smoother.max_decel", err)) return false;
  }
  if (vs.contains("deadband_velocity")) {
    if (!parseTwist3(vs["deadband_velocity"], out.deadband_velocity, "velocity_smoother.deadband_velocity", err)) return false;
  }
  return velocity_smoother::validateParams(out, err);
}

}  // namespace

GateNodeCore::GateNodeCore(GateParams p, double chassis_arm_grace_s, SafetyPipelineConfig safety)
    : logic_(p), collision_(std::move(safety.collision)), smoother_(safety.smoother),
      chassis_arm_grace_s_(chassis_arm_grace_s) {}

void GateNodeCore::on_scan(double t, const nav_costmap::LaserScan& scan) {
  collision_.onScan(t, scan);
}

void GateNodeCore::disarm(const std::string& why) {
  if(execution_v2_ && execution_v2_->state()["armed"]==true)execution_actions_.append(execution_v2_->stop(why,execution_now_));
  if (armed_) pending_cancel_ = why;
  if (execution_ && execution_->state()["armed"]==true) execution_->stop(execution_now_,why);
  armed_ = false;
  smoother_.reset();
}

void GateNodeCore::on_chassis(double t, bool armed, const std::string& reason) {
  if(execution_v2_)return;
  if (armed_ && !armed && t - armed_since_ > chassis_arm_grace_s_ + 1e-9) disarm("chassis:" + reason);
}

void GateNodeCore::on_cmd(double t, double vx, double vy, double wz,const nlohmann::json& execution) { command_execution_=execution;logic_.on_cmd(t, vx, vy, wz); }

void GateNodeCore::on_cancel_request(double, const std::string& goal_id, const nlohmann::json& execution) {
  if (!execution.empty() && !dora_nav::execution::valid(execution,goal_id)) return;
  if (armed_ && user_cancels_.size() < max_user_cancels) user_cancels_.push_back({goal_id,execution});
}

void GateNodeCore::on_status(double t, int code) { logic_.on_status(t, code); }

void GateNodeCore::on_estop(double, bool on,uint64_t now_ns) {
  if(execution_||execution_v2_)execution_now_=now_ns;
  estop_ = on;
  logic_.on_estop(on);
  if(on&&execution_v2_)stop_execution_v2("estop",now_ns);
  if (on) {
    smoother_.reset();
    disarm("estop");  // the e-stop also disarms: releasing it does not re-arm
  }
}

void GateNodeCore::on_arm(double t, bool arm,uint64_t now_ns) {
  if(execution_||execution_v2_)execution_now_=now_ns;
  if(execution_v2_){if(!arm)stop_execution_v2("disarm",now_ns);return;}
  if (arm && execution_) return;
  if (arm && estop_) return;  // no arming while the e-stop is held
  if (!arm) { disarm("disarm"); return; }
  if (!armed_) armed_since_ = t;
  armed_ = true;
}

GateNodeCore::Tick GateNodeCore::tick(double t,uint64_t now_ns) {
  execution_now_=now_ns;
  // /2 applies one curvature-preserving limiter after all zero-output checks.
  auto out=logic_.output(t,!execution_v2_);
  if(execution_v2_){execution_actions_.append(execution_v2_->tick(now_ns));execution_actions_.append(execution_v2_->filter(out.first,command_execution_,now_ns));armed_=execution_v2_->state()["armed"].get<bool>();}
  if(execution_) {
    out.first=execution_->filter(now_ns,out.first,command_execution_);
    if(execution_->state()["armed"]!=true)disarm(execution_->state()["reason"]);
    if(execution_->take_cancel()&&pending_cancel_.empty())pending_cancel_="execution_stop";
  }
  Tick k;
  k.armed = armed_; k.estop = estop_;
  const bool loc_lost = logic_.take_cancel_request(t, true);  // a message in Dora: always "ready"
  std::string why = pending_cancel_;
  if (!why.empty()) {
    repeat_reason_ = why; repeat_at_ = t + cancel_repeat_s;
    user_cancels_.clear();  // a disarm / e-stop cancels every goal: a disarm in the same tick wins
  } else if (!repeat_reason_.empty() && (armed_ || t >= repeat_at_ - 1e-9)) {
    if (!armed_) why = repeat_reason_;  // still disarmed: repeat once; re-armed meanwhile: drop it
    repeat_reason_.clear();
  }
  if (why.empty() && !loc_lost && !user_cancels_.empty()) {  // a user's cancel; after a loc_lost one in this tick
    why = "user"; k.cancel_goal_id = user_cancels_.front().goal_id; k.cancel_execution=user_cancels_.front().execution; user_cancels_.pop_front();
  }
  k.cancel = loc_lost || !why.empty();
  k.cancel_reason = !why.empty() ? why : (loc_lost ? "loc_lost" : "");
  pending_cancel_.clear();

  const bool safety_enabled = !execution_ && !execution_v2_ &&
                              (collision_.params().enabled || smoother_.params().enabled);
  k.safety_active = safety_enabled;
  if (safety_enabled) {
    k.collision_reason = "ok";
    k.speed_scale = 1.0;
    k.smoothed = false;
  }

  if (estop_) { smoother_.reset(); k.reason = "estop"; return k; }
  if (!armed_) { smoother_.reset(); k.reason = "disarmed"; return k; }
  if (out.second != "ok") { smoother_.reset(); k.cmd = out.first; k.reason = out.second; return k; }

  if (safety_enabled) {
    if (collision_.params().enabled) {
      const auto mr = collision_.evaluate(t, out.first.vx, out.first.vy, out.first.wz);
      k.collision_reason = mr.reason;
      k.speed_scale = mr.speed_scale;
      if (mr.stopped) {
        smoother_.reset();
        k.cmd = Twist{0.0, 0.0, 0.0};
        k.reason = "ok";
        return k;
      }
      out.first = Twist{mr.vx, mr.vy, mr.wz};
    }
    if (smoother_.params().enabled) {
      auto sm = smoother_.smooth(t, velocity_smoother::Twist2D{out.first.vx, out.first.vy, out.first.wz});
      const auto& gp = logic_.params();
      if (gp.max_vx) sm.vx = std::min(std::max(sm.vx, gp.min_vx.value_or(0.0)), *gp.max_vx);
      sm.vy = std::min(std::max(sm.vy, -gp.max_vy), gp.max_vy);
      if (gp.max_wz) sm.wz = std::min(std::max(sm.wz, -*gp.max_wz), *gp.max_wz);
      out.first = Twist{sm.vx, sm.vy, sm.wz};
      k.smoothed = true;
    }
  }

  k.cmd = out.first; k.reason = out.second;
  return k;
}

void GateNodeCore::enable_execution(const nlohmann::json& config) {
  execution_=std::make_unique<ExecutionGate>(config);armed_=false;
}
void GateNodeCore::on_execution_localization(const nlohmann::json& sample,uint64_t now){execution_now_=now;if(execution_v2_)execution_actions_.append(execution_v2_->on_localization(sample,now));if(execution_)execution_->observe_localization(sample,now);}
void GateNodeCore::on_execution_feedback(const nlohmann::json& sample,uint64_t now){execution_now_=now;if(execution_v2_)execution_actions_.append(execution_v2_->on_feedback(sample,now));if(execution_)execution_->observe_feedback(sample,now);}
nlohmann::json GateNodeCore::execution_state() const {return execution_v2_?execution_v2_->state():(execution_?execution_->state():nlohmann::json());}
nlohmann::json GateNodeCore::on_execution(double t,uint64_t now,const nlohmann::json& request){
  using J=nlohmann::json;using dora_nav::execution::uint64;
  execution_now_=now;J reply={{"id",request.value("id",J())},{"ok",false}};
  if(execution_v2_){if(estop_&&request.value("op",std::string())=="rearm"){execution_actions_.relay_replies.push_back({{"id",request.value("id",J())},{"ok",false},{"phase","final"},{"error","estop"},{"value",nullptr}});}else execution_actions_.append(execution_v2_->on_control(request,now));return J();}
  if(!execution_)return reply;
  try {
    if(request.size()!=3||!request.at("id").is_string())return reply;
    const auto op=request.at("op").get<std::string>();const auto& p=request.at("params");bool ok=false;J value;
    if(op=="bind")ok=execution_->bind(p);
    else if(op=="renew")ok=execution_->renew(p,now);
    else if(op=="revoke"&&p.size()==1){ok=execution_->revoke(uint64(p.at("control_epoch")),now);value=execution_->state();value.erase("armed");value.erase("reason");value.erase("boot_id");value["revoked"]=ok;}
    else if(op=="retire"&&user_cancels_.size()<max_user_cancels){
      ok=execution_->retire(p,now);
      if(ok){user_cancels_.push_back({p.at("backend_goal_id"),p});value={{"robot_id",p.at("robot_id")},{"resource",p.at("resource")},{"backend_instance",p.at("backend_instance")},{"control_epoch",p.at("control_epoch")},{"backend_goal_id",p.at("backend_goal_id")},{"retired",true}};}
    }else if(op=="rearm"&&p.size()==3&&!estop_&&p.at("reason").is_string()&&!p.at("reason").get<std::string>().empty()){
      ok=execution_->rearm(uint64(p.at("expected_epoch")),uint64(p.at("new_epoch")),now);
      if(ok){armed_=true;armed_since_=t;value=execution_->state();}
    }else if(op=="evidence"&&p.empty()){value=execution_->evidence(now);ok=!value.is_null();}
    else if(op=="state"&&p.empty()){value=execution_->state();ok=true;}
    reply["ok"]=ok;reply["value"]=value;reply["state"]=execution_->state();
    if(execution_->state()["armed"]!=true)disarm(execution_->state()["reason"]);
  }catch(const std::exception&){reply["ok"]=false;}
  return reply;
}

bool loadGateConfig(const std::string& path, GateParams& p, double& chassis_arm_grace_s,
                    SafetyPipelineConfig& safety, nlohmann::json& execution_config, std::string& err) {
  std::ifstream f(path);
  if (!f) {
    err = "cannot open config file: " + path;
    return false;
  }
  nlohmann::json j;
  try {
    f >> j;
  } catch (const std::exception& e) {
    err = std::string("invalid JSON in ") + path + ": " + e.what();
    return false;
  }
  if (!j.is_object()) {
    err = path + ": root must be a JSON object";
    return false;
  }
  execution_config = j.value("execution", nlohmann::json());
  p.stale_cmd_s = j.value("stale_cmd_s", p.stale_cmd_s);
  p.stale_status_s = j.value("stale_status_s", p.stale_status_s);
  p.cancel_after_s = j.value("cancel_after_s", p.cancel_after_s);
  chassis_arm_grace_s = j.value("chassis_arm_grace_s", chassis_arm_grace_s);
  for (const char* k : {"max_vx", "max_wz"}) {
    std::optional<double>& cap = std::strcmp(k, "max_vx") == 0 ? p.max_vx : p.max_wz;
    if (j.contains(k) && j[k].is_number() && j[k].get<double>() > 0) cap = j[k].get<double>();
  }
  if (j.contains("min_vx") && j["min_vx"].is_number() && j["min_vx"].get<double>() <= 0) {
    p.min_vx = j["min_vx"].get<double>();
  }
  if (j.contains("max_vy")) {
    if (!j["max_vy"].is_number() || j["max_vy"].get<double>() < 0) {
      err = path + ": max_vy must be a number >= 0";
      return false;
    }
    p.max_vy = j["max_vy"].get<double>();
  }

  safety = SafetyPipelineConfig{};
  if (j.contains("collision_monitor") && !j["collision_monitor"].is_null()) {
    if (!parseCollisionConfig(j["collision_monitor"], safety.collision, err)) return false;
  }
  if (j.contains("velocity_smoother") && !j["velocity_smoother"].is_null()) {
    if (!parseSmootherConfig(j["velocity_smoother"], p, safety.smoother, err)) return false;
  }

  if (!execution_config.is_null() &&
      (safety.collision.enabled || safety.smoother.enabled)) {
    err = "collision_monitor / velocity_smoother cannot be enabled alongside execution (nav-exec/1 or nav-exec/2)";
    return false;
  }
  return true;
}

std::string startupLine(const std::string& cfg, const GateParams& p,
                        const SafetyPipelineConfig& safety) {
  std::ostringstream o;
  o << "[cmd_gate_dora] " << cfg << ": stale_cmd " << p.stale_cmd_s << " s, stale_status "
    << p.stale_status_s << " s, cancel_after " << p.cancel_after_s << " s, max_vx "
    << (p.max_vx ? std::to_string(*p.max_vx) : "off");
  if (p.min_vx) o << ", min_vx " << std::to_string(*p.min_vx);  // only when set: a robot without it logs as before
  o << ", max_wz " << (p.max_wz ? std::to_string(*p.max_wz) : "off");
  if (p.max_vy > 0) o << ", max_vy " << std::to_string(p.max_vy);  // only when set: vy forced to 0 logs as before
  o << "; starts DISARMED";
  if (safety.collision.enabled) {
    o << "; collision_monitor(zones=" << safety.collision.zones.size()
      << ", timeout=" << safety.collision.scan_timeout_s << "s)";
  }
  if (safety.smoother.enabled) {
    o << "; velocity_smoother(scale=" << (safety.smoother.scale_velocities ? "true" : "false") << ")";
  }
  return o.str();
}

}  // namespace cmd_gate_dora

namespace cmd_gate_dora {
void GateNodeCore::observe_execution_clocks(uint64_t before,uint64_t boot,uint64_t after) {
  execution_now_=after;
  if(execution_v2_){
    if(before>after||boot>uint64_t(INT64_MAX)||after>uint64_t(INT64_MAX)){stop_execution_v2("clock_invalid",after);return;}
    const auto low=int64_t(boot)-int64_t(after), high=int64_t(boot)-int64_t(before);
    if(clocks_v2_seen_&&(low>clocks_v2_high_||high<clocks_v2_low_)){stop_execution_v2("clock_discontinuity",after);}
    else if(clocks_v2_seen_){clocks_v2_low_=std::max(clocks_v2_low_,low);clocks_v2_high_=std::min(clocks_v2_high_,high);}
    else{clocks_v2_low_=low;clocks_v2_high_=high;clocks_v2_seen_=true;}
  }
  if(execution_ && !execution_->observe_clocks(before,boot,after)) disarm("clock_discontinuity");
}
}

namespace cmd_gate_dora {
void GateNodeCore::enable_execution_v2(const nlohmann::json& cfg,const std::string& own){execution_.reset();execution_v2_=std::make_unique<ExecutionGateV2>(cfg,own);armed_=false;}
GateActions GateNodeCore::take_execution_actions(){auto a=std::move(execution_actions_);execution_actions_={};return a;}
void GateNodeCore::stop_execution_v2(const std::string&reason,uint64_t now){if(execution_v2_)execution_actions_.append(execution_v2_->stop(reason,now));armed_=false;}
void GateNodeCore::on_execution_raw(const std::string&port,const std::string&wire,double t,uint64_t now){
 if(!execution_v2_)throw std::logic_error("/2 ingress without /2 config");
 try{
  auto j=dora_nav::execution_v2::strict_loads(wire);
  if(port=="execution_control")on_execution(t,now,j);
  else if(port=="chassis")on_execution_feedback(j,now);
  else if(port=="status"){on_execution_localization(j,now);on_status(t,j.at("status").get<int>());}
  else if(port=="cmd_vel"){
   const auto numeric=[](const nlohmann::json&v){
    if(!v.is_number()||!std::isfinite(v.get<double>()))throw std::invalid_argument("finite velocity required");
    return v.get<double>();
   };
   const auto&lin=j.at("linear");const auto&ang=j.at("angular");
   const double vx=numeric(lin.at("x")),vy=numeric(lin.at("y")),wz=numeric(ang.at("z"));
   nlohmann::json context;
   if(j.contains("execution")){
    if(!j.at("execution").is_object())throw std::invalid_argument("execution object required");
    if(!j.at("execution").empty())context=j.at("execution");
   }
   if(context.is_null()&&(vx!=0||vy!=0||wz!=0))throw std::invalid_argument("unscoped nonzero velocity");
   on_cmd(t,vx,vy,wz,context);
  }
  else if(port=="estop"){if(!j.at("estop").is_boolean())throw std::invalid_argument("estop bool");on_estop(t,j.at("estop"),now);}
  else if(port=="arm"){if(!j.at("arm").is_boolean())throw std::invalid_argument("arm bool");on_arm(t,j.at("arm"),now);}
  else if(port=="cancel_request")execution_actions_.append(execution_v2_->cancel_target(j,now));
  else throw std::invalid_argument("unknown execution input");
 }catch(const std::exception&){stop_execution_v2("invalid_"+port,now);}
}
}
