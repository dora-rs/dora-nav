#include "costmap_throttle.h"

namespace astar_planner {

bool CostmapThrottle::due(double t, uint64_t hash) const {
  if (!any_) return true;
  const double dt = t - last_t_;
  return dt >= min_ && (hash != last_hash_ || dt >= resend_);
}

}  // namespace astar_planner
