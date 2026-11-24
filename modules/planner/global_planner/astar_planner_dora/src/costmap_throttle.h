// CostmapThrottle: when the planner sends its costmap. Due when >= min_period since the last send and either the costmap
// changed (hash) or >= resend since the last send. The first call is always due.
#pragma once

#include <cstdint>

namespace astar_planner {

class CostmapThrottle {
 public:
  CostmapThrottle(double min_period_s = 1.0, double resend_s = 5.0) : min_(min_period_s), resend_(resend_s) {}
  bool due(double t, uint64_t hash) const;
  void sent(double t, uint64_t hash) { any_ = true; last_t_ = t; last_hash_ = hash; }

 private:
  double min_, resend_;
  bool any_ = false;
  double last_t_ = 0;
  uint64_t last_hash_ = 0;
};

}  // namespace astar_planner
