#include "execution_gate.h"
#include <algorithm>
#include <cmath>
using dora_nav::execution::uint64;
namespace cmd_gate_dora {
namespace {
double number(const nlohmann::json& j){if(!j.is_number()||!std::isfinite(j.get<double>())||j.get<double>()<0)throw std::invalid_argument("nonnegative finite number required");return j.get<double>();}
uint64_t sat_add(uint64_t a,uint64_t b){return b>UINT64_MAX-a?UINT64_MAX:a+b;}
}
ExecutionGate::ExecutionGate(const J& c):cfg_(c){
  for(const char* key:{"robot_id","resource","boot_id","localization_source","feedback_source"})
    if(!dora_nav::execution::identifier(c.at(key)))throw std::invalid_argument("invalid gate configuration identity");
  lease_ns_=uint64(c.at("lease_ns"));source_age_=uint64(c.at("source_max_age_ns"));stop_window_=uint64(c.at("stop_window_ns"));
  if(!lease_ns_||!source_age_||!stop_window_)throw std::invalid_argument("gate durations must be positive");
  max_linear_=number(c.at("max_linear_m_s"));max_angular_=number(c.at("max_angular_rad_s"));
  stop_linear_=number(c.at("stop_linear_m_s"));stop_angular_=number(c.at("stop_angular_rad_s"));
  const auto& n=c.at("max_goals");if(!n.is_number_integer()||n.get<int64_t>()<1||n.get<int64_t>()>4096)throw std::invalid_argument("gate capacity out of range");capacity_=n.get<size_t>();
}
bool ExecutionGate::observe_clocks(uint64_t before,uint64_t boot,uint64_t after) {
  if(before>after || after>INT64_MAX || boot>INT64_MAX) {
    stop(after,"clock_discontinuity");loc_=J();feedback_=J();stationary_start_=J();fresh_after_=after;return false;
  }
  // Bracket BOOTTIME with MONOTONIC reads. The offset interval accounts for
  // scheduling between syscalls without inventing a robot-specific tolerance.
  int64_t low=int64_t(boot)-int64_t(after),high=int64_t(boot)-int64_t(before);
  bool stable=!clocks_seen_ || (low<=offset_high_ && high>=offset_low_);
  if(!clocks_seen_ || !stable) {offset_low_=low;offset_high_=high;clocks_seen_=true;}
  else {offset_low_=std::max(offset_low_,low);offset_high_=std::min(offset_high_,high);}
  if(!stable) {
    stop(after,"clock_discontinuity");loc_=J();feedback_=J();stationary_start_=J();fresh_after_=after;
  }
  return stable;
}
bool ExecutionGate::bind(const J& b){
  try{if(b.size()!=4)return false;for(const char* k:{"robot_id","resource","boot_id"})if(b.at(k)!=cfg_.at(k))return false;
    if(!dora_nav::execution::identifier(b.at("backend_instance")))return false;
    if(!binding_.empty())return binding_==b;
    binding_=b;return true;
  }catch(const std::exception&){return false;}
}
bool ExecutionGate::scope(const J& c) const {
  if(binding_.empty())return false;
  for(auto it=binding_.begin();it!=binding_.end();++it)if(!c.contains(it.key())||c.at(it.key())!=it.value())return false;
  return true;
}
bool ExecutionGate::fresh(const J& t,uint64_t now) const {
  try{if(t.size()!=3||t.at("clock_domain")!=cfg_.at("boot_id"))return false;
    auto v=uint64(t.at("value_ns")),u=uint64(t.at("uncertainty_ns"));
    return u<=v&&v-u>=fresh_after_&&v<=now&&u<=now-v&&now-(v-u)<=source_age_;
  }catch(const std::exception&){return false;}
}
void ExecutionGate::stop(uint64_t now,const std::string& reason){
  if(armed_||!active_.empty())cancel_=true;
  armed_=false;active_=J();deadline_=0;sequence_=0;reason_=reason;
  barrier_=std::max(barrier_,now);stationary_start_=J();
}
bool ExecutionGate::expire(uint64_t now){
  if(now<last_now_){stop(last_now_,"clock_invalid");return true;}last_now_=now;
  if(!active_.empty()&&(now>=deadline_||!fresh(loc_,now)||feedback_.empty()||!fresh(feedback_.at("source_timestamp"),now))){stop(now,"execution_expired");return true;}
  return false;
}
bool ExecutionGate::revoke(uint64_t epoch,uint64_t now){
  expire(now);if(binding_.empty()||epoch<epoch_||epoch==0)return false;
  // Idempotent revoke does not erase the stationary window on each poll.
  if(epoch==epoch_&&!armed_&&active_.empty())return true;
  epoch_=epoch;stop(now,"revoked");return true;
}
bool ExecutionGate::stationary(uint64_t now) const {
  try{if(feedback_.empty()||stationary_start_.empty()||!fresh(feedback_.at("source_timestamp"),now))return false;
    const auto& end=feedback_.at("source_timestamp");auto v=uint64(end.at("value_ns")),u=uint64(end.at("uncertainty_ns"));
    auto a=uint64(stationary_start_.at("value_ns")),b=uint64(stationary_start_.at("uncertainty_ns"));
    return v>=u&&v-u>barrier_&&v-u>=a&&b<=v-u-a&&v-u-a-b>=stop_window_
      &&feedback_.at("fault_clear")==true&&feedback_.at("local_reset_ready")==true;
  }catch(const std::exception&){return false;}
}
bool ExecutionGate::rearm(uint64_t expected,uint64_t next,uint64_t now){
  expire(now);if(binding_.empty()||expected==UINT64_MAX||next!=expected+1)return false;
  if(armed_&&epoch_==next)return true; // a lost reset acknowledgement, no motion
  if(armed_||epoch_!=expected||!stationary(now)||!fresh(loc_,now))return false;
  epoch_=next;armed_=true;reason_="awaiting_lease";return true;
}
bool ExecutionGate::same_target(const J& a,const J& b) const {
  if(a.empty()||b.empty())return false;
  for(const char* k:{"robot_id","resource","task_id","backend_goal_id","backend_instance","boot_id","control_epoch","hard_deadline_ns"})
    if(!b.contains(k)||a.at(k)!=b.at(k))return false;
  return true;
}
bool ExecutionGate::renew(const J& r,uint64_t now){
  if(expire(now)||!armed_)return false;
  try{
    if(r.size()!=11)return false;J c=r;c.erase("sequence");c.erase("valid_until_ns");
    const auto id=c.at("backend_goal_id").get<std::string>();
    if(!dora_nav::execution::valid(c,id)||!scope(c)||uint64(c.at("control_epoch"))!=epoch_||retired_.count(id))return false;
    const auto seq=uint64(r.at("sequence")),hard=uint64(c.at("hard_deadline_ns")),until=uint64(r.at("valid_until_ns"));
    const double linear=number(c.at("limits").at("linear_speed_m_s")),angular=number(c.at("limits").at("angular_speed_rad_s"));
    if(!seq||seq<=sequence_||until<=now||until>hard||hard<=now||linear>max_linear_||angular>max_angular_)return false;
    if(!active_.empty()&&(!same_target(active_,c)||linear>number(active_["limits"]["linear_speed_m_s"])||angular>number(active_["limits"]["angular_speed_rad_s"])))return false;
    if(!fresh(loc_,now)||feedback_.empty()||!fresh(feedback_.at("source_timestamp"),now))return false;
    active_=c;sequence_=seq;deadline_=std::min({hard,until,sat_add(now,lease_ns_)});reason_="lease";return true;
  }catch(const std::exception&){return false;}
}
bool ExecutionGate::retire(const J& c,uint64_t now){
  expire(now);
  try{const auto id=c.at("backend_goal_id").get<std::string>();
    if(!dora_nav::execution::valid(c,id)||!scope(c)||uint64(c.at("control_epoch"))>epoch_)return false;
    if(!retired_.count(id)&&retired_.size()>=capacity_){stop(now,"history_full");return false;}
    retired_.insert(id);
    if(same_target(active_,c)){active_=J();deadline_=0;sequence_=0;reason_="target_retired";}
    return true;
  }catch(const std::exception&){return false;}
}
void ExecutionGate::observe_localization(const J& sample,uint64_t now){
  try{if(sample.at("source_id")!=cfg_.at("localization_source")||sample.at("valid")!=true||sample.at("status")!=0||!fresh(sample.at("source_timestamp"),now))throw std::invalid_argument("invalid localization");loc_=sample.at("source_timestamp");}
  catch(const std::exception&){loc_=J();if(!active_.empty())stop(now,"localization_invalid");}
}
void ExecutionGate::observe_feedback(const J& sample,uint64_t now){
  try{
    if(sample.at("source_id")!=cfg_.at("feedback_source")||sample.at("valid")!=true||!fresh(sample.at("source_timestamp"),now)||!sample.at("fault_clear").is_boolean()||!sample.at("local_reset_ready").is_boolean())throw std::invalid_argument("invalid feedback");
    double linear=number(sample.at("linear_speed_m_s")),angular=number(sample.at("angular_speed_rad_s"));
    auto t=uint64(sample.at("source_timestamp").at("value_ns"));
    if(!feedback_.empty()&&t<=uint64(feedback_.at("source_timestamp").at("value_ns")))return;
    if(feedback_.empty()||!fresh(feedback_.at("source_timestamp"),now)||linear>stop_linear_||angular>stop_angular_)stationary_start_=J();
    feedback_=sample;
    if(linear<=stop_linear_&&angular<=stop_angular_&&stationary_start_.empty())stationary_start_=sample.at("source_timestamp");
    if(sample.at("fault_clear")!=true)stop(now,"chassis_fault");
  }catch(const std::exception&){feedback_=J();stationary_start_=J();if(!active_.empty())stop(now,"feedback_invalid");}
}
Twist ExecutionGate::filter(uint64_t now,Twist cmd,const J& c){
  if(expire(now)||!armed_||active_.empty()||!same_target(active_,c))return {};
  if(!std::isfinite(cmd.vx)||!std::isfinite(cmd.vy)||!std::isfinite(cmd.wz)){stop(now,"invalid_command");return {};}
  double limit=number(active_["limits"]["linear_speed_m_s"]),angular=number(active_["limits"]["angular_speed_rad_s"]);
  double speed=std::hypot(cmd.vx,cmd.vy);if(speed>limit){cmd.vx*=limit/speed;cmd.vy*=limit/speed;}
  cmd.wz=std::clamp(cmd.wz,-angular,angular);return cmd;
}
ExecutionGate::J ExecutionGate::state() const {J out=binding_.is_object()?binding_:J::object();out["control_epoch"]=std::to_string(epoch_);out["armed"]=armed_;out["reason"]=reason_;return out;}
ExecutionGate::J ExecutionGate::evidence(uint64_t now) const {
  if(!stationary(now))return J();
  return {{"robot_id",cfg_["robot_id"]},{"resource",cfg_["resource"]},{"control_epoch",std::to_string(epoch_)},{"source_id",cfg_["feedback_source"]},{"sampled_at",stationary_start_},{"confirmed_at",feedback_["source_timestamp"]},{"linear_speed_m_s",feedback_["linear_speed_m_s"]},{"angular_speed_rad_s",feedback_["angular_speed_rad_s"]}};
}
bool ExecutionGate::take_cancel(){bool out=cancel_;cancel_=false;return out;}
}
