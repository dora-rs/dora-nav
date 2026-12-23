#include "trust_node_core.h"

#include <cmath>

namespace loc_trust_dora {
using namespace dora_nav::source;
namespace {
std::string pose_identity(double t,const Pose2& p){return Json{{"t",t},{"x",p.x},{"y",p.y},{"yaw",p.yaw}}.dump();}
bool finite_pose2(double t,const Pose2& p){return std::isfinite(t)&&std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.yaw);}
}
void TrustNodeCore::configureSource(SourceContext context){source_=std::move(context);source_->policy.bindings[source_->output.source_id]=source_->output.source_instance;inputs_=std::make_unique<SourceInputs>(source_->policy);}
void TrustNodeCore::onExecutionReset(const ResetRef& ref){if(source_&&accept_reset(reset_ref_,ref,source_->policy)){reset();onInitialPose(now_.value_or(0.));}}
void TrustNodeCore::onTick(uint64_t now){tick_ns_=now;}
void TrustNodeCore::resetHdlWindow(){
  hdl_=std::make_unique<HdlSignals>(hp_);
  for(int i=0;i<hp_.match_window_n;++i)hdl_->on_hdl_pose(now_.value_or(0),"INVALID",{},0,0);
}
void TrustNodeCore::invalidateSource(const std::string& slot){
  if(!inputs_)return;
  if(slot=="correction")resetHdlWindow();
  if(slot=="transform"||(slot!="odom"&&slot!="cloud"&&slot!="correction"))held_transform_.reset();
  if(slot=="odom"||slot=="cloud"||slot=="correction"||slot=="transform")inputs_->clear(slot);else inputs_->clear();
}
void TrustNodeCore::rejectSourcePacket(const std::string& slot,std::string_view packet){invalidateSource(slot);if(inputs_)inputs_->reject(slot,packet);}
bool TrustNodeCore::observe(const std::string& slot,std::optional<Basis> basis,const std::string& payload,bool geometry_ok,bool require_reset) {
  if(!source_)return true;
  if(!geometry_ok||(require_reset&&(!reset_ref_||!basis||!basis->reset_ref||!same_reset(*reset_ref_,*basis->reset_ref)))) {
    if(basis){basis->valid=false;basis->reason="unusable_localization_input";}
  }
  return inputs_->observe(slot,basis,payload)==ObservationDecision::accepted;
}
Basis TrustNodeCore::executionStatus(uint64_t now,const SourcePolicy& policy) {
  if(!source_)throw std::logic_error("source mode disabled");
  std::vector<Basis> deps;bool complete=true;
  for(auto slot:{"odom","cloud","correction","transform"}) {
    auto b=inputs_->get(slot);if(b)deps.push_back(in_role(*b,slot));else complete=false;
  }
  if(matched_odom_basis_)deps.push_back(in_role(*matched_odom_basis_,"robot_at_transform"));else complete=false;
  auto p=policy;p.reset_ref=reset_ref_;p.bindings[source_->output.source_id]=source_->output.source_instance;
  auto out=derive_basis(source_->output,0,generation_,deps,p,reset_ref_);
  const auto status=poll(0);
  if(!complete||!reset_ref_){out.valid=false;out.reason="incomplete_localization";}
  else if(!tick_ns_||!source_->tick_timeout_ns||now<*tick_ns_||now-*tick_ns_>=source_->tick_timeout_ns){out.valid=false;out.reason="tick_unavailable";}
  else if(!status||status->status!=0){out.valid=false;out.reason=("localization:"+(status?status->reason:"uninitialized")).substr(0,256);}
  else if(!valid_at(out,p,now)){out.valid=false;out.reason="expired_localization_dependencies";}
  if(last_execution_){auto previous=*last_execution_;previous.seq=0;if(encode_basis(previous)==encode_basis(out))return *last_execution_;}
  if(sequence_==UINT64_MAX)throw std::overflow_error("trust sequence");out.seq=++sequence_;last_execution_=out;return out;
}


TrustNodeCore::TrustNodeCore(TrustParams tp, LioParams lp, HdlSignalParams hp) : tp_(tp), lp_(lp), hp_(hp) { reset(); }

void TrustNodeCore::reset() {
  if(generation_==UINT64_MAX)throw std::overflow_error("trust generation");++generation_;
  if(inputs_)inputs_->clear();
  lt_ = std::make_unique<LocTrust>(tp_);
  lio_ = std::make_unique<LioHealth>(lp_);
  hdl_ = std::make_unique<HdlSignals>(hp_);
  odom_.clear();matched_odom_basis_.reset();held_transform_.reset();
  last_poll_t_.reset();
}

void TrustNodeCore::advance(double t) {
  if (!now_ || t > *now_) now_ = t;
}

void TrustNodeCore::onInitialPose(double t,std::optional<std::string> session,bool manual) {
  if(!source_&&!manual&&!odom_session_.matches(session)) {
    if(session)pending_initial_pose_=PendingInitialPose{t,*session};
    return;
  }
  // A manual choice supersedes an automatic proposal still in transit.
  if(manual)pending_initial_pose_.reset();
  lt_->on_initialpose(now_ ? *now_ : t);   // the data clock, whatever clock stamped the message
}

void TrustNodeCore::onOdom(double t, const Pose2& p,std::optional<Basis> basis,std::optional<std::string> session) {
  const auto decision=source_?dora_nav::OdomSession::Decision::accepted:odom_session_.observe(session);
  if(decision==dora_nav::OdomSession::Decision::rejected)return;
  if(!observe("odom",basis,pose_identity(t,p),finite_pose2(t,p)))return;
  if (decision == dora_nav::OdomSession::Decision::changed ||
      (source_ && odom_generation_ && basis && *odom_generation_ != basis->generation) ||
      (last_odom_t_ && dora_nav::OdomSession::timeDiscontinuity(*last_odom_t_, t, !source_ && session))) {
    reset();
    now_ = t;   // a clock jump back moves the data clock back too
    ++restarts_;
  }
  if(source_&&basis)odom_generation_=basis->generation;
  last_odom_t_ = t;
  advance(t);
  odom_.push_back({t,p,basis});
  while (odom_.size() > 2 && odom_.front().first < t - 2.0) odom_.pop_front();
  lio_->on_odom(t, p.x, p.y, p.yaw);
  if(!source_&&pending_initial_pose_&&odom_session_.matches(pending_initial_pose_->session)) {
    const auto pending=std::move(*pending_initial_pose_);
    pending_initial_pose_.reset();
    onInitialPose(pending.t,pending.session);
  }
  settleHeldTransform(t,t);
}

void TrustNodeCore::onCloud(double t,std::optional<Basis> basis) {
  if(std::isfinite(t))settleHeldTransform(std::nullopt,t);
  if(!observe("cloud",basis,Json{{"t",t}}.dump(),std::isfinite(t)))return;
  if (!std::isfinite(t)) return;
  advance(t);
  lio_->on_scan(t);
}

void TrustNodeCore::onMapPose(double t, const std::string& status, std::optional<double> fitness, double std_xy,
                              double std_yaw_deg,std::optional<Basis> basis) {
  if(std::isfinite(t))settleHeldTransform(std::nullopt,t);
  if(source_) {
    const bool usable=status=="CORRECTED"&&std::isfinite(t)&&fitness&&std::isfinite(*fitness)&&std::isfinite(std_xy)&&std::isfinite(std_yaw_deg)
      &&reset_ref_&&basis&&basis->reset_ref&&same_reset(*reset_ref_,*basis->reset_ref);
    if(basis&&!usable){basis->valid=false;basis->reason="unusable_localization_input";}
    const auto decision=inputs_->observe("correction",basis,Json{{"t",t},{"status",status},{"fitness",fitness?Json(*fitness):Json(nullptr)},{"std_xy",std_xy},{"std_yaw",std_yaw_deg}}.dump());
    if(decision==ObservationDecision::duplicate)return;
    if(!basis||(correction_seq_&&(basis->seq<=*correction_seq_||basis->seq-*correction_seq_!=1)))resetHdlWindow();
    if(basis&&(!correction_seq_||basis->seq>*correction_seq_))correction_seq_=basis->seq;
    if(basis&&correction_generation_&&*correction_generation_!=basis->generation){
      resetHdlWindow();inputs_->clear("transform");matched_odom_basis_.reset();held_transform_.reset();
    }
    if(basis)correction_generation_=basis->generation;
    if(!usable||decision!=ObservationDecision::accepted){
      // Failed matches and rejected evidence are misses, not absent history.
      const auto at=std::isfinite(t)?std::max(t,now_.value_or(t)):now_.value_or(0);
      advance(at);hdl_->on_hdl_pose(at,"INVALID",{},0,0);
      lt_->on_mcl_status(at,hdl_->mcl_status(),hdl_->match_ratio());return;
    }
  }
  advance(t);
  hdl_->on_hdl_pose(t, status, fitness, std_xy, std_yaw_deg);
  lt_->on_mcl_status(t, hdl_->mcl_status(), hdl_->match_ratio());
  lt_->on_pose(t, hdl_->std_xy(), hdl_->std_xy(), hdl_->std_yaw_rad());
}

void TrustNodeCore::onMapOdom(double t, const Pose2& mo,std::optional<Basis> basis,std::optional<std::string> session) {
  if(!source_&&!odom_session_.matches(session))return;
  if(held_transform_){auto held=std::move(*held_transform_);held_transform_.reset();applyMapOdom(held.t,held.map_odom,std::move(held.basis));}
  if(source_&&std::isfinite(t)) {
    // Only a transform observe() would accept may wait for its odom. Anything it would
    // invalidate is applied at once, so loc_trust stops vouching immediately instead of
    // keeping the previous valid transform in force while this one is held.
    const bool acceptable=basis&&basis->valid&&finite_pose2(t,mo)&&reset_ref_&&basis->reset_ref&&same_reset(*reset_ref_,*basis->reset_ref);
    bool matched=false;
    for(const auto& o:odom_)matched|=std::abs(o.first-t)<kMatchWindowS;
    if(acceptable&&!matched&&(odom_.empty()||odom_.back().first<t)){held_transform_=HeldTransform{t,mo,std::move(basis)};return;}
  }
  applyMapOdom(t,mo,std::move(basis));
}

void TrustNodeCore::settleHeldTransform(std::optional<double> odom_t,double data_t) {
  if(!held_transform_)return;
  if(!(odom_t&&*odom_t>=held_transform_->t)&&data_t<held_transform_->t+kMatchWindowS)return;
  auto held=std::move(*held_transform_);held_transform_.reset();
  applyMapOdom(held.t,held.map_odom,std::move(held.basis));
}

void TrustNodeCore::applyMapOdom(double t, const Pose2& mo,std::optional<Basis> basis) {
  if(!observe("transform",basis,pose_identity(t,mo),finite_pose2(t,mo),true))return;
  advance(t);
  Pose2 ob{0, 0, 0};   // the robot's odom pose at this stamp (nearest within 0.1 s)
  double best = kMatchWindowS;
  matched_odom_basis_.reset();
  for (const auto& o : odom_)
    if (std::abs(o.first - t) < best) { best = std::abs(o.first - t); ob = o.second;matched_odom_basis_=o.basis; }
  lt_->on_map_odom(t, mo.x, mo.y, mo.yaw, ob);
}

std::optional<TrustStatus> TrustNodeCore::poll(double min_period_s) {
  if (!now_) return std::nullopt;
  if (last_poll_t_ && *now_ - *last_poll_t_ < min_period_s - 1e-9 && *now_ >= *last_poll_t_) return std::nullopt;
  last_poll_t_ = *now_;
  const auto ls = lio_->status(*now_);
  lt_->on_lio_health(*now_, ls.first);
  const auto s = lt_->status(*now_);
  return TrustStatus{*now_, s.first, s.second, ls.first, ls.second};
}

}  // namespace loc_trust_dora
