#pragma once
#include <deque>
#include <map>
#include <optional>
#include "dora_nav/execution_v2.hpp"
namespace cmd_gate_dora {
class StopWindow {
 public:
  using J=nlohmann::json;
  StopWindow(J policy,J binding);
  void observe(const J& snapshot,uint64_t now_ns);
  void fence(const J& ack);
  void invalidate();
  std::optional<J> evidence(const J& context,uint64_t now_ns) const;
 private:
  J policy_,binding_,fence_,last_publication_;
  std::map<std::string,J> latest_;
  std::map<std::string,std::deque<J>> history_;
  uint64_t last_now_=0,sequence_=0;
  size_t capacity_;
};
}
