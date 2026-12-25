// CostmapThrottle: when the planner sends its costmap. Due when >= min_period since the last send and either the
// costmap changed (hash) or >= resend since the last send. The first call is always due.
#pragma once

#include <cstdint>

namespace astar_planner {

class CostmapThrottle {
 public:
  CostmapThrottle(double min_period_s = 1.0, double resend_s = 5.0) : min_(min_period_s), resend_(resend_s) {}
  bool due(double t, uint64_t hash) const;
  void sent(double t, uint64_t hash) {
    failures_ = 0;
    any_ = true;
    last_t_ = t;
    last_hash_ = hash;
  }
  bool failed(double t) {
    retry_at_ = t + min_;
    return ++failures_ % 60 == 1;
  }

 private:
  double min_, resend_;
  bool any_ = false;
  uint64_t failures_ = 0;
  double retry_at_ = 0;
  double last_t_ = 0;
  uint64_t last_hash_ = 0;
};

// CostmapTiming: max / mean of the costmap-check time over a window; report() is true at most once per period_s,
// and then returns the window's stats and starts a new window.
class CostmapTiming {
 public:
  struct Stats {
    double max_ms = 0, mean_ms = 0;
    unsigned long count = 0;
  };
  explicit CostmapTiming(double period_s = 60.0) : period_(period_s) {}
  // Add one sample taken at time t (seconds, steady clock). Returns true and fills `out` when a report is due.
  bool add(double t, double ms, Stats& out);

 private:
  double period_;
  bool started_ = false;
  double start_t_ = 0, max_ = 0, sum_ = 0;
  unsigned long n_ = 0;
};

}  // namespace astar_planner
