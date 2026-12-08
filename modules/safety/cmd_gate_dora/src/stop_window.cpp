#include "stop_window.h"
#include <algorithm>
#include <cmath>
#include <limits>
namespace cmd_gate_dora {
namespace {
using J=nlohmann::json;using dora_nav::execution_v2::parse_message;
using dora_nav::execution_v2::encode_message;using dora_nav::execution_v2::uint64;
J checked(const char*k,const J&j){return parse_message(k,encode_message(k,j));}
uint64_t low(const J&t){return uint64(t.at("value_ns"))-uint64(t.at("uncertainty_ns"));}
uint64_t high(const J&t){return uint64(t.at("value_ns"))+uint64(t.at("uncertainty_ns"));}
J cover(uint64_t lo,uint64_t hi,const J&boot){auto mid=lo+(hi-lo)/2;return {{"clock_domain",boot},{"value_ns",std::to_string(mid)},{"uncertainty_ns",std::to_string(std::max(mid-lo,hi-mid))}};}
double nonnegative(const J&v){if(!v.is_number()||!std::isfinite(v.get<double>())||v.get<double>()<0)throw std::invalid_argument("measurement limit");return v.get<double>();}
}
StopWindow::StopWindow(J p,J b):policy_(std::move(p)),binding_(checked("Binding",b)){
 if(!policy_.at("simulated").is_boolean()||!uint64(policy_.at("window_ns"))||!policy_.at("history_capacity").is_number_integer())throw std::invalid_argument("window config");
 auto count=policy_.at("history_capacity").get<int64_t>();if(count<2||count>65536)throw std::invalid_argument("history capacity");capacity_=size_t(count);
 nonnegative(policy_.at("stop_linear"));nonnegative(policy_.at("stop_angular"));
 const auto&roles=policy_.at("sources");if(roles.size()!=3)throw std::invalid_argument("observation roles");
 for(auto r:{"system","linear_motion","yaw_motion"}){const auto&p=roles.at(r);if(!uint64(p.at("max_age_ns"))||!uint64(p.at("max_gap_ns")))throw std::invalid_argument("source deadline");nonnegative(p.at("error_bound"));}
}
void StopWindow::invalidate(){history_.clear();}
void StopWindow::fence(const J&raw){auto a=checked("FenceAck",raw);if(a.at("request").at("binding")!=binding_||a.at("request").at("simulated")!=policy_.at("simulated"))throw std::invalid_argument("fence scope");if(!fence_.is_null()){if(a==fence_)return;if(uint64(a.at("fence_seq"))<=uint64(fence_.at("fence_seq")))throw std::invalid_argument("fence conflict");}fence_=a;invalidate();}
void StopWindow::observe(const J&raw,uint64_t now){
 try{
  if(now<last_now_)throw std::invalid_argument("clock rollback");last_now_=now;
  auto m=checked("DriverFeedback",raw);
  if(m.at("binding")!=binding_||m.at("simulated")!=policy_.at("simulated")||m.at("source_id")!=policy_.at("feedback_source"))throw std::invalid_argument("feedback scope");
  if(m.at("valid")!=true){invalidate();return;}
  bool broken=false;
  std::map<std::string,bool> newer;
  for(auto r:{"system","linear_motion","yaw_motion"}){
   const auto&s=m.at("sources").at(r);const auto&p=policy_.at("sources").at(r);
   if(s.at("source_id")!=p.at("source_id")||s.at("source_instance")!=p.at("source_instance")||s.at("valid")!=true||s.at("source_timestamp").is_null())throw std::invalid_argument("source identity/validity");
   const auto&t=s.at("source_timestamp");if(t.at("clock_domain")!=binding_.at("boot_id")||high(t)>now||now-low(t)>=uint64(p.at("max_age_ns")))throw std::invalid_argument("source time");
   if(std::string(r)!="system")nonnegative(std::abs(s.at("values").at(std::string(r)=="linear_motion"?"linear_m_s":"yaw_rad_s").get<double>()));
   auto it=latest_.find(r);newer[r]=true;
   if(it!=latest_.end()){
    const auto old=uint64(it->second.at("seq")),seq=uint64(s.at("seq"));
    if(seq<old)throw std::invalid_argument("source rollback");
    if(seq==old){if(s!=it->second)throw std::invalid_argument("source conflict");newer[r]=false;}
    else {const auto&prev=it->second.at("source_timestamp");if(low(t)<low(prev)||high(t)<high(prev))throw std::invalid_argument("source time rollback");if(old==UINT64_MAX||seq!=old+1||high(t)-low(prev)>uint64(p.at("max_gap_ns")))broken=true;}
   }
  }
  auto seq=uint64(m.at("sample_seq"));
  if(!last_publication_.is_null()){
   if(seq<sequence_)throw std::invalid_argument("publication rollback");
   if(seq==sequence_){if(m!=last_publication_)throw std::invalid_argument("publication conflict");return;}
   if(sequence_==UINT64_MAX||seq!=sequence_+1)broken=true;
  }
  if(!last_publication_.is_null()&&m.at("measurement_error")!=last_publication_.at("measurement_error"))broken=true;
  if(broken)invalidate();
  last_publication_=m;sequence_=seq;
  for(auto r:{"system","linear_motion","yaw_motion"})if(newer[r]){
   auto s=m.at("sources").at(r);latest_[r]=s;
   // Wire errors can only tighten an explicitly configured measurement bound.
   double error=policy_.at("sources").at(r).at("error_bound");
   if(std::string(r)!="system")error=std::max(error,nonnegative(m.at("measurement_error").at(std::string(r)=="linear_motion"?"linear_m_s":"angular_rad_s")));
   s["error_bound"]=error;auto&h=history_[r];h.push_back(s);while(h.size()>capacity_)h.pop_front();
  }
 }catch(...){invalidate();throw;}
}
std::optional<StopWindow::J> StopWindow::evidence(const J&raw,uint64_t now)const{
 const auto c=checked("FenceContext",raw);if(fence_.is_null()||c.at("ack")!=fence_)throw std::invalid_argument("wrong fence");
 auto barrier=std::max(uint64(fence_.at("ack_at_ns")),uint64(c.at("receipt_ns")));if(now<barrier||now<last_now_)throw std::invalid_argument("future fence/clock");
 uint64_t start_lo=UINT64_MAX,start_hi=0,end_lo=UINT64_MAX,end_hi=0;J roles=J::object();double linear=0,angular=0;
 for(auto r:{"system","linear_motion","yaw_motion"}){
  auto it=history_.find(r);if(it==history_.end())return {};const auto&p=policy_.at("sources").at(r);std::vector<J>run;
  const bool motion=std::string(r)!="system",islinear=std::string(r)=="linear_motion";
  for(const auto&s:it->second){const auto&t=s.at("source_timestamp");double speed=motion?std::abs(s.at("values").at(islinear?"linear_m_s":"yaw_rad_s").get<double>())+s.at("error_bound").get<double>():0;
   if(low(t)<=barrier|| (motion&&speed>policy_.at(islinear?"stop_linear":"stop_angular").get<double>())){run.clear();continue;}run.push_back(s);
  }
  if(run.size()<2)return {};const auto&first=run.front();const auto&last=run.back();const auto&begin=first.at("source_timestamp");const auto&end=last.at("source_timestamp");
  if(high(end)>now||now-low(end)>=uint64(p.at("max_age_ns")))return {};
  uint64_t gap=0;double peak=0;for(size_t i=0;i<run.size();++i){const auto&s=run[i];if(i){const auto&prev=run[i-1];if(uint64(s.at("seq"))!=uint64(prev.at("seq"))+1)return {};gap=std::max(gap,high(s.at("source_timestamp"))-low(prev.at("source_timestamp")));}if(motion)peak=std::max(peak,std::abs(s.at("values").at(islinear?"linear_m_s":"yaw_rad_s").get<double>())+s.at("error_bound").get<double>());}
  if(gap>uint64(p.at("max_gap_ns")))return {};
  start_lo=std::min(start_lo,low(begin));start_hi=std::max(start_hi,high(begin));end_lo=std::min(end_lo,low(end));end_hi=std::max(end_hi,high(end));
  roles[r]={{"source_id",first.at("source_id")},{"source_instance",first.at("source_instance")},{"first_seq",first.at("seq")},{"last_seq",last.at("seq")},{"first_timestamp",begin},{"last_timestamp",end},{"max_gap_ns",std::to_string(gap)},{"max_speed",peak}};
  if(islinear)linear=peak;else if(motion)angular=peak;
 }
 auto start=cover(start_lo,start_hi,binding_.at("boot_id")),end=cover(end_lo,end_hi,binding_.at("boot_id"));
 if(low(start)<=barrier||low(end)<high(start)||low(end)-high(start)<uint64(policy_.at("window_ns")))return {};
 J proof={{"robot_id",binding_.at("robot_id")},{"resource",binding_.at("resource")},{"control_epoch",fence_.at("request").at("control_epoch")},{"source_id",policy_.at("feedback_source")},{"sampled_at",start},{"confirmed_at",end},{"linear_speed_m_s",linear},{"angular_speed_rad_s",angular}};
 return J{{"v",2},{"binding",binding_},{"simulated",policy_.at("simulated")},{"fence",c},{"roles",roles},{"evidence",proof}};
}
}
