#pragma once
// Native Nav execution metadata. This is not the AIEP/public SDK wire codec.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <nlohmann/json.hpp>

namespace dora_nav::execution {
using Json=nlohmann::json;
inline uint64_t uint64(const Json& value) {
  if (!value.is_string()) throw std::invalid_argument("execution uint64 must be a string");
  const auto s=value.get<std::string>();
  if (s.empty() || s.size()>20 || (s.size()>1 && s[0]=='0')) throw std::invalid_argument("invalid uint64");
  uint64_t result=0;
  for (char c:s) {
    if (c<'0'||c>'9' || result>(std::numeric_limits<uint64_t>::max()-static_cast<unsigned>(c-'0'))/10)
      throw std::invalid_argument("invalid uint64");
    result=result*10+static_cast<unsigned>(c-'0');
  }
  return result;
}
inline bool identifier(const Json& value) {
  if (!value.is_string()) return false;
  const auto s=value.get<std::string>(); if(s.empty()||s.size()>128) return false;
  for(char c:s) if(!((c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='_'||c=='.'||c==':'||c=='-')) return false;
  return true;
}
inline bool valid(const Json& e,const std::string& id) {
  try {
    if (!e.is_object() || e.size()!=9) return false;
    for(const char* key:{"robot_id","resource","task_id","backend_goal_id","backend_instance","boot_id"})
      if(!identifier(e.at(key))) return false;
    if(e.at("backend_goal_id")!=id || uint64(e.at("control_epoch"))==0 || uint64(e.at("hard_deadline_ns"))==0) return false;
    const auto& limits=e.at("limits"); if(!limits.is_object()||limits.size()!=2) return false;
    for(const char* key:{"linear_speed_m_s","angular_speed_rad_s"}) {
      const auto& v=limits.at(key); if(!v.is_number()||!std::isfinite(v.get<double>())||v.get<double>()<0) return false;
    }
    return true;
  } catch(const std::exception&) {return false;}
}
// A new backend instance starts a fresh dataflow. Within that lifetime, never
// evict identities to make space: rejection is safer than repeating a motion.
class GoalGuard {
 public:
  explicit GoalGuard(size_t capacity=4096):capacity_(capacity){}
  bool admit(const std::string& id,double x,double y,std::optional<double> yaw,const Json& execution) {
    if(execution.empty()) return instance_.empty(); // no unscoped preemption after SDK binding
    if(!valid(execution,id)||!std::isfinite(x)||!std::isfinite(y)||(yaw&&!std::isfinite(*yaw))) return false;
    const auto scope=Json::array({execution.at("robot_id"),execution.at("resource"),execution.at("backend_instance"),execution.at("boot_id")}).dump();
    if(!instance_.empty()&&instance_!=scope) return false;
    const auto epoch=uint64(execution.at("control_epoch"));
    if(blocked_||epoch<highest_epoch_)return false;
    Json payload={{"x",x},{"y",y},{"yaw",yaw?Json(*yaw):Json(nullptr)},{"execution",execution}};
    // Replay and conflicting reuse both refuse new side effects. The ingress
    // journal distinguishes them in its response; this layer cannot re-execute.
    if(goals_.count(id)||goals_.size()>=capacity_) return false;
    goals_.emplace(id,std::move(payload));instance_=scope;highest_epoch_=epoch;return true;
  }
  bool retire(const std::string& id,const Json& execution) {
    if(!valid(execution,id))return false;
    const auto scope=Json::array({execution.at("robot_id"),execution.at("resource"),execution.at("backend_instance"),execution.at("boot_id")}).dump();
    if(!instance_.empty()&&instance_!=scope)return false;
    if(!goals_.count(id)) {
      if(goals_.size()>=capacity_) {blocked_=true;return false;}
      goals_.emplace(id,Json{{"retired",true},{"execution",execution}});
    }
    instance_=scope;
    highest_epoch_=std::max(highest_epoch_,uint64(execution.at("control_epoch")));
    return true;
  }
 private:
  size_t capacity_;
  uint64_t highest_epoch_=0;
  bool blocked_=false;
  std::string instance_;
  std::map<std::string,Json> goals_;
};
inline bool scoped_cancel(const std::string& active_id,const Json& active,const std::string& id,const Json& context) {
  if(id.empty()&&context.empty())return true; // trusted gate-wide safety withdrawal
  return !active.empty() && id==active_id && context==active;
}
} // namespace dora_nav::execution
