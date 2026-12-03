#pragma once
#include "gate_logic.h"
#include "dora_nav/execution_contract.hpp"
#include <set>

namespace cmd_gate_dora {
// Optional SDK authority, evaluated on the final gate's own timer. All times
// are absolute CLOCK_MONOTONIC nanoseconds in the explicitly bound boot.
// Control methods are called only from the trusted navcmd dataflow channel.
class ExecutionGate {
 public:
  explicit ExecutionGate(const nlohmann::json& config);
  bool observe_clocks(uint64_t mono_before,uint64_t boottime,uint64_t mono_after);
  bool bind(const nlohmann::json& scope);
  bool renew(const nlohmann::json& renewal,uint64_t now);
  bool revoke(uint64_t epoch,uint64_t now);
  bool retire(const nlohmann::json& context,uint64_t now);
  bool rearm(uint64_t expected,uint64_t next,uint64_t now);
  void stop(uint64_t now,const std::string& reason);
  void observe_localization(const nlohmann::json& sample,uint64_t now);
  void observe_feedback(const nlohmann::json& sample,uint64_t now);
  Twist filter(uint64_t now,Twist command,const nlohmann::json& context);
  nlohmann::json state() const;
  nlohmann::json evidence(uint64_t now) const;
  bool take_cancel();
 private:
  using J=nlohmann::json;
  bool scope(const J& context) const;
  bool fresh(const J& timestamp,uint64_t now) const;
  bool stationary(uint64_t now) const;
  bool expire(uint64_t now);
  bool same_target(const J& a,const J& b) const;
  J cfg_,binding_,active_,loc_,feedback_,stationary_start_;
  uint64_t epoch_=0,sequence_=0,deadline_=0,last_now_=0,barrier_=0;
  bool clocks_seen_=false;
  int64_t offset_low_=0,offset_high_=0;
  uint64_t fresh_after_=0;
  uint64_t lease_ns_,source_age_,stop_window_;
  double max_linear_,max_angular_,stop_linear_,stop_angular_;
  size_t capacity_;
  bool armed_=false,cancel_=false;
  std::string reason_="startup";
  std::set<std::string> retired_;
};
}
