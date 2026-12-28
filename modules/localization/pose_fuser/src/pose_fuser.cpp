#include "pose_fuser.h"
namespace pose_fuser {
using namespace dora_nav::source;
namespace {
std::string identity(double t,const Eigen::Isometry3d& pose){Json j={{"t",t},{"matrix",Json::array()}};for(int r=0;r<4;++r)for(int c=0;c<4;++c)j["matrix"].push_back(pose(r,c));return j.dump();}
bool finite(double t,const Eigen::Isometry3d& pose){return std::isfinite(t)&&pose.matrix().allFinite()&&std::abs(pose.linear().determinant()-1)<1e-5&&(pose.linear().transpose()*pose.linear()-Eigen::Matrix3d::Identity()).norm()<1e-5;}
uint64_t next(uint64_t& seq){if(seq==UINT64_MAX)throw std::overflow_error("fuser sequence");return ++seq;}
}
PoseFuser::PoseFuser(double h,double g,double r):history_s_(h),max_gap_s_(g),restart_gap_s_(r){}
void PoseFuser::configureSource(SourceContext context){source_=std::move(context);source_->policy.bindings[source_->output.source_id]=source_->output.source_instance;source_->policy.bindings[source_->output.source_id+".transform"]=source_->output.source_instance;inputs_=std::make_unique<SourceInputs>(source_->policy);reset();}
void PoseFuser::validateOutput(FuserOutput& out,uint64_t now) const {
  if(!source_)return;
  auto validate=[&](std::optional<Basis>& b,SourcePolicy policy) {
    if(!b||!b->valid)return;policy.reset_ref=reset_ref_;
    if(!valid_at(*b,policy,now)){b->valid=false;b->reason="expired_fusion_dependencies";}
  };
  validate(out.map_odom_basis,select_roles(source_->policy,{"correction","alignment"}));
  validate(out.map_base_basis,source_->policy);
}
void PoseFuser::reset(){odom_.clear();pending_.clear();map_odom_.reset();transform_basis_.reset();if(inputs_)inputs_->clear();next(generation_);}
bool PoseFuser::onExecutionReset(const ResetRef& ref){if(!source_||!accept_reset(reset_ref_,ref,source_->policy))return false;reset();return true;}
Basis PoseFuser::rejectSourcePacket(const std::string& slot,std::string_view packet){if(inputs_)inputs_->reject(slot,packet);return invalidateSource("invalid_source_packet");}
Basis PoseFuser::invalidateSource(const std::string& reason){if(!source_)throw std::logic_error("source mode disabled");reset();auto b=invalid_basis(source_->output,next(pose_seq_),reason);b.generation=generation_;b.reset_ref=reset_ref_;return b;}
PoseFuser::Match PoseFuser::odomAt(double t,OdomMatch& out) const {
  if(odom_.empty()||t>odom_.back().t)return Match::kNotYet;
  if(t<odom_.front().t)return Match::kNever;
  size_t i=0;while(i<odom_.size()&&odom_[i].t<t)++i;
  if(i<odom_.size()&&odom_[i].t==t){out={odom_[i].pose,odom_[i].basis,{},0};return Match::kOk;}
  if(i==0||i==odom_.size())return Match::kNever;
  const auto& a=odom_[i-1];const auto& b=odom_[i];if(b.t-a.t>max_gap_s_)return Match::kNever;
  out.weight=(t-a.t)/(b.t-a.t);out.pose=Eigen::Isometry3d::Identity();
  out.pose.translation()=(1-out.weight)*a.pose.translation()+out.weight*b.pose.translation();
  out.pose.linear()=Eigen::Quaterniond(a.pose.linear()).slerp(out.weight,Eigen::Quaterniond(b.pose.linear())).toRotationMatrix();
  out.before_basis=a.basis;out.after_basis=b.basis;return Match::kOk;
}
void PoseFuser::applyCorrection(const StampedPose& correction,const OdomMatch& match,FuserOutput& out) {
  map_odom_=correction.pose*match.pose.inverse();out.map_odom=map_odom_;
  if(source_) {
    auto config=source_->output;config.source_id+=".transform";
    auto policy=select_roles(source_->policy,{"correction","alignment"});policy.reset_ref=reset_ref_;
    std::vector<Basis> deps;
    if(correction.basis)deps.push_back(in_role(*correction.basis,"correction"));
    if(match.before_basis)deps.push_back(in_role(*match.before_basis,"alignment"));
    if(match.after_basis)deps.push_back(in_role(*match.after_basis,"alignment"));
    transform_basis_=derive_basis(config,next(transform_seq_),generation_,deps,policy,reset_ref_);
    if(!reset_ref_||!correction.basis||!match.before_basis||(match.weight>0&&!match.after_basis)) {
      transform_basis_->valid=false;transform_basis_->reason="incomplete_alignment";
    }
    out.map_odom_basis=transform_basis_;
  }
}
void PoseFuser::resolvePending(FuserOutput& out) {
  while(!pending_.empty()) {
    OdomMatch match;auto result=odomAt(pending_.front().t,match);if(result==Match::kNotYet)break;
    if(result==Match::kOk)applyCorrection(pending_.front(),match,out);else ++dropped_;
    pending_.pop_front();
  }
}
FuserOutput PoseFuser::onOdom(double t,const Eigen::Isometry3d& pose,std::optional<Basis> basis,std::optional<std::string> session) {
  FuserOutput out;
  if(!source_) {
    const auto decision=odom_session_.observe(session);
    if(decision==dora_nav::OdomSession::Decision::rejected)return out;
    if(decision==dora_nav::OdomSession::Decision::changed){reset();out.reset=true;}
  }
  if(source_) {
    if(!finite(t,pose)){out.map_base_basis=invalidateSource("invalid_odometry");return out;}
    auto decision=inputs_->observe("odom",basis,identity(t,pose));
    if(decision==ObservationDecision::duplicate)return out;
    if(decision!=ObservationDecision::accepted){out.map_base_basis=invalidateSource("odometry_source");return out;}
    if(odom_generation_&&*odom_generation_!=basis->generation){reset();out.reset=true;}
    odom_generation_=basis->generation;
  }
  if (!odom_.empty() && dora_nav::OdomSession::timeDiscontinuity(odom_.back().t, t, !source_ && session, restart_gap_s_)) {
    reset();
    out.reset = true;
  }
  if(!odom_.empty()&&t==odom_.back().t)odom_.back()={t,pose,basis};else odom_.push_back({t,pose,basis});
  while(odom_.size()>2&&odom_.front().t<t-history_s_)odom_.pop_front();
  resolvePending(out);
  if(map_odom_) {
    out.map_base=*map_odom_*pose;
    if(source_) {
      std::vector<Basis> deps;if(basis)deps.push_back(in_role(*basis,"odom"));if(transform_basis_)deps.push_back(*transform_basis_);
      auto policy=source_->policy;policy.reset_ref=reset_ref_;
      out.map_base_basis=derive_basis(source_->output,next(pose_seq_),generation_,deps,policy,reset_ref_);
    }
  }
  return out;
}
FuserOutput PoseFuser::onMapPose(double t,const Eigen::Isometry3d& pose,std::optional<Basis> basis,const std::string& status) {
  FuserOutput out;
  if(source_) {
    bool admissible=finite(t,pose)&&status=="CORRECTED"&&reset_ref_&&basis&&basis->reset_ref&&same_reset(*reset_ref_,*basis->reset_ref);
    if(!admissible&&basis){basis->valid=false;basis->reason="invalid_correction";}
    auto decision=inputs_->observe("correction",basis,identity(t,pose)+status);
    if(decision==ObservationDecision::duplicate)return out;
    if(!admissible||decision!=ObservationDecision::accepted){out.map_base_basis=invalidateSource("correction_source");return out;}
    if(correction_generation_&&*correction_generation_!=basis->generation){reset();out.reset=true;}
    correction_generation_=basis->generation;
  }
  OdomMatch match;switch(odomAt(t,match)) {
    case Match::kOk:applyCorrection({t,pose,basis},match,out);break;
    case Match::kNotYet:pending_.push_back({t,pose,basis});if(pending_.size()>kMaxPending){pending_.pop_front();++dropped_;}break;
    case Match::kNever:++dropped_;break;
  }
  return out;
}
}
