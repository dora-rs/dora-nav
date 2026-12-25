#include "costmap_throttle.h"

namespace astar_planner {

bool CostmapThrottle::due(double t, uint64_t hash) const {
  if (failures_) return t >= retry_at_;
  if (!any_) return true;
  const double dt = t - last_t_;
  return dt >= min_ && (hash != last_hash_ || dt >= resend_);
}

bool CostmapTiming::add(double t, double ms, Stats& out) {
  if (!started_) {
    started_ = true;
    start_t_ = t;
  }
  if (ms > max_) max_ = ms;
  sum_ += ms;
  ++n_;
  if (t - start_t_ < period_) return false;
  out.max_ms = max_;
  out.mean_ms = sum_ / static_cast<double>(n_);
  out.count = n_;
  start_t_ = t;
  max_ = 0;
  sum_ = 0;
  n_ = 0;
  return true;
}

}  // namespace astar_planner
