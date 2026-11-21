// Plan 5c: small pose helpers for loc_refine. Header-only, ROS-free.
#pragma once
#include <Eigen/Geometry>
#include <cmath>

namespace superlio_loc_refine {

inline double yaw_of(const Eigen::Isometry3d& T) { return std::atan2(T.linear()(1, 0), T.linear()(0, 0)); }

inline Eigen::Isometry3d pose2d(double x, double y, double yaw) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << x, y, 0;
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}

// map->base at scan time, moved to "now" by the odom motion since the scan:
//   T_map_base_now = T_map_base_scan * T_odom_base_scan^-1 * T_odom_base_now
inline Eigen::Isometry3d carry_forward(const Eigen::Isometry3d& map_base_scan, const Eigen::Isometry3d& odom_base_scan,
                                       const Eigen::Isometry3d& odom_base_now) {
  return map_base_scan * odom_base_scan.inverse() * odom_base_now;
}

// final review M2: odom motion between two poses is plausible for carrying a result forward (a Super-LIO restart
// resets the odom frame and shows up as an arbitrary jump)
inline bool plausible_motion(const Eigen::Isometry3d& odom_a, const Eigen::Isometry3d& odom_b, double max_m,
                             double max_deg) {
  const Eigen::Isometry3d d = odom_a.inverse() * odom_b;
  return d.translation().head<2>().norm() <= max_m && std::abs(yaw_of(d)) <= max_deg * M_PI / 180.0;
}

}  // namespace superlio_loc_refine
