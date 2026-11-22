// cloudToScan -- pointcloud_to_laserscan semantics: points (base frame, XYZI) with z_min <= z <= z_max and
// range_min <= hypot(x, y) <= range_max fall in bin floor((atan2(y, x) - angle_min) / increment); each bin keeps the
// nearest; ceil((angle_max - angle_min) / increment) bins; empty bins are +inf. Tracer: superlio_bringup scan_tracer.yaml.
#pragma once

#include <cmath>
#include <cstddef>

#include "laser_scan.h"

namespace nav_costmap {

struct ScanParams {
  double z_min = 0.10, z_max = 0.60, range_min = 0.15, range_max = 8.0;
  double angle_min = -M_PI, angle_max = M_PI, increment = 0.00873;
};

LaserScan cloudToScan(double stamp, const float* xyzi, size_t n_points, const ScanParams& p);

}  // namespace nav_costmap
