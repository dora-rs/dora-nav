#include "execution_pose.h"
namespace pure_pursuit {
using namespace dora_nav::source;
void ExecutionPoseCache::observe(const Json& j,uint64_t now) {
  try {
    auto b=parse_basis(j.at("basis"));
    if(j.at("frame")!="map"||!finite_pose(j)||j.at("source_id")!=b.source_id||boolean(j.at("valid"))!=b.valid||
       boolean(j.at("simulated"))!=b.simulated||!b.source_timestamp||j.at("source_timestamp")!=encode_time(*b.source_timestamp))throw std::invalid_argument("pose mirrors/frame");
    if(j.contains("header")&&j.at("header").value("frame_id",std::string())!="map")throw std::invalid_argument("pose header frame");
    const auto& p=j.at("pose").at("position");const auto& q=j.at("pose").at("orientation");
    double qx=q.at("x"),qy=q.at("y"),qz=q.at("z"),qw=q.at("w");
    nav_costmap::Pose2D pose{p.at("x"),p.at("y"),std::atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))};
    for(auto item:std::vector<std::pair<std::string,double>>{{"x",pose.x},{"y",pose.y},{"yaw",pose.yaw}})
      if(j.contains(item.first)&&(!j.at(item.first).is_number()||!std::isfinite(j.at(item.first).get<double>())||std::abs(j.at(item.first).get<double>()-item.second)>1e-9))throw std::invalid_argument("flat/nested pose");
    double speed=0;if(j.contains("twist")){auto& v=j.at("twist").at("linear").at("x");if(!v.is_number()||!std::isfinite(v.get<double>()))throw std::invalid_argument("pose speed");speed=v;}
    auto decision=inputs_.observe("pose",b,j.dump());
    if(decision==ObservationDecision::duplicate)return;
    value_.reset();
    if(decision!=ObservationDecision::accepted||!policy_.reset_ref||!valid_at(b,policy_,now))return;
    value_=VerifiedPose{pose,speed,now,std::move(b)};
  }catch(const std::exception&){value_.reset();inputs_.reject("pose",j.dump());}
}
std::optional<VerifiedPose> ExecutionPoseCache::usable(uint64_t now) const {
  if(!value_||!policy_.reset_ref||now<value_->observed_at_ns||!valid_at(value_->basis,policy_,now))return {};
  return value_;
}
void ExecutionPoseCache::onExecutionReset(const ResetRef& ref){
  try{if(accept_reset(policy_.reset_ref,ref,policy_))invalidate("reset");}
  catch(...){invalidate("bad_reset");throw;}
}
RppController::Output updateScoped(RppController& ctl,const ExecutionPoseCache& cache,double t,uint64_t now) {
  auto pose=cache.usable(now);const auto context=ctl.executionContext();
  if(!pose||context.empty()||context.at("boot_id")!=pose->basis.boot_id||now>=dora_nav::execution::uint64(context.at("hard_deadline_ns")))return ctl.rejectPose(t,"invalid_source_pose");
  auto out=ctl.update(t,pose->pose,pose->speed,t-double(now-pose->observed_at_ns)*1e-9);
  const auto completed=encode_time({now,0,pose->basis.boot_id});
  for(auto& event:out.events)if(event.state=="SUCCEEDED") {
    event.result["final_pose"]["source_id"]=pose->basis.source_id;
    event.result["final_pose"]["source_timestamp"]=encode_time(*pose->basis.source_timestamp);
    event.result["completed_at"]=completed;
    event.arrival={{"execution",event.execution},{"basis",encode_basis(pose->basis)},{"completed_at",completed}};
  }
  return out;
}
}
