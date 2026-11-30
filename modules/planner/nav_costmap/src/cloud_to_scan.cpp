#include "cloud_to_scan.h"

#include <limits>
#include <optional>

#include "footprint.h"

namespace nav_costmap {

LaserScan cloudToScan(double stamp, const float* xyzi, size_t n_points, const ScanParams& p) {
  LaserScan s;
  s.stamp = stamp;
  s.angle_min = static_cast<float>(p.angle_min);
  s.angle_increment = static_cast<float>(p.increment);
  s.range_min = static_cast<float>(p.range_min);
  s.range_max = static_cast<float>(p.range_max);
  const size_t bins = static_cast<size_t>(std::ceil((p.angle_max - p.angle_min) / p.increment));
  s.ranges.assign(bins, std::numeric_limits<float>::infinity());
  std::optional<Footprint> self;
  if (p.self_filter.size() >= 3) self.emplace(p.self_filter);
  for (size_t i = 0; i < n_points; ++i) {
    const float x = xyzi[4 * i], y = xyzi[4 * i + 1], z = xyzi[4 * i + 2];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z < p.z_min || z > p.z_max) continue;
    const double r = std::hypot(x, y);
    if (r < p.range_min || r > p.range_max) continue;
    if (self && self->containsLocal(x, y)) continue;  // the robot's own body
    const double a = std::atan2(y, x);
    if (a < p.angle_min || a > p.angle_max) continue;
    const size_t k = std::min(bins - 1, static_cast<size_t>((a - p.angle_min) / p.increment));
    if (r < s.ranges[k]) s.ranges[k] = static_cast<float>(r);
  }
  return s;
}

}  // namespace nav_costmap
