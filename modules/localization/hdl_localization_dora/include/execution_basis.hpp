#pragma once
#include <dora_nav/source_derive.hpp>
#include <mutex>
namespace hdl_execution {
using namespace dora_nav::source;
struct HdlWorkBasis {
  Basis cloud;std::vector<Basis> consumed_imu;uint64_t generation=0;
  std::optional<ResetRef> reset_ref;bool offset_proven=true;
};
class HdlBasisState {
 public:
  HdlBasisState(SourceContext context,bool imu):context_(std::move(context)),imu_required_(imu){}
  uint64_t beginReset(const ResetRef& ref) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto b=context_.policy.bindings.find(ref.source_id);
    if(b==context_.policy.bindings.end()||b->second!=ref.source_instance)throw std::invalid_argument("reset binding");
    if(reset_) {
      if(reset_->source_id!=ref.source_id||reset_->source_instance!=ref.source_instance||ref.seq<reset_->seq)throw std::invalid_argument("reset ordering");
      if(same_reset(*reset_,ref))return generation_;
    }
    reset_=ref;advance();return generation_;
  }
  HdlWorkBasis capture(Basis cloud) {
    std::lock_guard<std::mutex> lock(mutex_);return {std::move(cloud),{},generation_,reset_,true};
  }
  uint64_t generation() const {std::lock_guard<std::mutex> lock(mutex_);return generation_;}
  Basis resetNotice() {
    std::lock_guard<std::mutex> lock(mutex_);
    return invalid("localization_reset");
  }
  Basis invalidate(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);advance();return invalid(reason);
  }
  std::optional<Basis> finish(const HdlWorkBasis& work,const std::string& status,const Json& pose) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(work.generation!=generation_)return {};
    auto policy=context_.policy;policy.reset_ref=reset_;
    std::vector<Basis> deps={work.cloud};deps.insert(deps.end(),work.consumed_imu.begin(),work.consumed_imu.end());
    auto result=derive_basis(context_.output,next(),generation_,deps,policy,reset_);
    if(!reset_||!work.reset_ref||!same_reset(*reset_,*work.reset_ref)||status!="CORRECTED"||!finite_pose(pose)||
        (imu_required_&&work.consumed_imu.empty())||!work.offset_proven) {
      result.valid=false;
      if (result.reason.empty()) result.reason="uncorrected_or_incomplete";
    }
    return result;
  }
  void tick(uint64_t now){std::lock_guard<std::mutex> lock(mutex_);last_tick_=now;}
  bool publishable(const Basis& basis,uint64_t now) const {
    std::lock_guard<std::mutex> lock(mutex_);auto policy=context_.policy;policy.reset_ref=reset_;
    return basis.generation==generation_&&last_tick_&&now>=*last_tick_&&context_.tick_timeout_ns&&
      now-*last_tick_<context_.tick_timeout_ns&&valid_at(basis,policy,now);
  }
 private:
  uint64_t next(){if(seq_==UINT64_MAX)throw std::overflow_error("HDL sequence");return ++seq_;}
  void advance(){if(generation_==UINT64_MAX)throw std::overflow_error("HDL generation");++generation_;}
  Basis invalid(const std::string& reason){auto b=invalid_basis(context_.output,next(),reason);b.generation=generation_;b.reset_ref=reset_;return b;}
  SourceContext context_;bool imu_required_;mutable std::mutex mutex_;uint64_t generation_=0,seq_=0;
  std::optional<ResetRef> reset_;std::optional<uint64_t> last_tick_;
};
}
