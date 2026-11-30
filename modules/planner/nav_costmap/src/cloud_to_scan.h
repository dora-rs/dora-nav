// cloudToScan -- pointcloud_to_laserscan semantics: points (base frame, XYZI) with z_min <= z <= z_max and
// range_min <= hypot(x, y) <= range_max fall in bin floor((atan2(y, x) - angle_min) / increment); each bin keeps the
// nearest; ceil((angle_max - angle_min) / increment) bins; empty bins are +inf. Tracer: superlio_bringup scan_tracer.yaml.
// self_filter (optional, >= 3 vertices): a polygon in the base frame (the robot footprint grown by the profile's
// obstacles.self_filter_margin); points strictly inside it are the robot's own body and are dropped before binning,
// so a bin keeps the nearest point outside it. Empty = no self-filter (as before).
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include "laser_scan.h"

namespace nav_costmap {

struct ScanParams {
  double z_min = 0.10, z_max = 0.60, range_min = 0.15, range_max = 8.0;
  double angle_min = -M_PI, angle_max = M_PI, increment = 0.00873;
  std::vector<std::array<double, 2>> self_filter;
};

LaserScan cloudToScan(double stamp, const float* xyzi, size_t n_points, const ScanParams& p);

}  // namespace nav_costmap
