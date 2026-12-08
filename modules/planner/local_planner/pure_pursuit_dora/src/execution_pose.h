#pragma once
#include "rpp_controller.h"
#include "dora_nav/source_context.hpp"
#include "dora_nav/source_inputs.hpp"
namespace pure_pursuit {
struct VerifiedPose {
  nav_costmap::Pose2D pose;double speed=0;uint64_t observed_at_ns=0;
  dora_nav::source::Basis basis;
};
class ExecutionPoseCache {
 public:
  explicit ExecutionPoseCache(dora_nav::source::SourcePolicy policy):policy_(std::move(policy)),inputs_(policy_){}
  void observe(const nlohmann::json& value,uint64_t now_ns);
  std::optional<VerifiedPose> usable(uint64_t now_ns) const;
  void invalidate(const std::string& reason){(void)reason;value_.reset();inputs_.clear("pose");}
  void onExecutionReset(const dora_nav::source::ResetRef& ref);
 private:
  dora_nav::source::SourcePolicy policy_;dora_nav::source::SourceInputs inputs_;
  std::optional<VerifiedPose> value_;
};
RppController::Output updateScoped(RppController& controller,const ExecutionPoseCache& cache,double t,uint64_t now_ns);
}
