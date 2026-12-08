#include "gate_node_core.h"

#include <sstream>
#include <cmath>

namespace cmd_gate_dora {

GateNodeCore::GateNodeCore(GateParams p, double chassis_arm_grace_s) : logic_(p), chassis_arm_grace_s_(chassis_arm_grace_s) {}

void GateNodeCore::disarm(const std::string& why) {
  if(execution_v2_ && execution_v2_->state()["armed"]==true)execution_actions_.append(execution_v2_->stop(why,execution_now_));
  if (armed_) pending_cancel_ = why;
  if (execution_ && execution_->state()["armed"]==true) execution_->stop(execution_now_,why);
  armed_ = false;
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
  if (on) disarm("estop");  // the e-stop also disarms: releasing it does not re-arm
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

  if (estop_) { k.reason = "estop"; return k; }
  if (!armed_) { k.reason = "disarmed"; return k; }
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

std::string startupLine(const std::string& cfg, const GateParams& p) {
  std::ostringstream o;
  o << "[cmd_gate_dora] " << cfg << ": stale_cmd " << p.stale_cmd_s << " s, stale_status "
    << p.stale_status_s << " s, cancel_after " << p.cancel_after_s << " s, max_vx "
    << (p.max_vx ? std::to_string(*p.max_vx) : "off");
  if (p.min_vx) o << ", min_vx " << std::to_string(*p.min_vx);  // only when set: a robot without it logs as before
  o << ", max_wz " << (p.max_wz ? std::to_string(*p.max_wz) : "off");
  if (p.max_vy > 0) o << ", max_vy " << std::to_string(p.max_vy);  // only when set: vy forced to 0 logs as before
  o << "; starts DISARMED";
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
