// Plan 5c (spec §4.1): stack the last window_s of lidar frames into the newest base_footprint frame with
// Super-LIO's odom->base_footprint, so one relocalization sees a dense (~1 s) Mid-360 cloud. ROS-free.
#pragma once
#include <Eigen/Geometry>
#include <deque>
#include <vector>

namespace superlio_loc_refine {

class ScanAccumulator {
 public:
  explicit ScanAccumulator(double window_s = 1.0, float voxel = 0.05f) : window_s_(window_s), voxel_(voxel) {}
  // frame at time t (seconds, one clock), base pose in odom at that time, points in base_footprint
  void add(double t, const Eigen::Isometry3d& T_odom_base, const std::vector<Eigen::Vector3f>& pts_in_base);
  // all frames within window_s of the newest, in the newest frame's base_footprint, voxelized (first point per cell)
  std::vector<Eigen::Vector3f> cloud_in_latest_base() const;
  size_t size() const { return frames_.size(); }
  double span_s() const { return frames_.empty() ? 0.0 : frames_.back().t - frames_.front().t; }
  size_t num_points() const;
  // newest frame (the frame cloud_in_latest_base() is expressed in); valid only if size() > 0
  double latest_t() const { return frames_.back().t; }
  const Eigen::Isometry3d& latest_pose() const { return frames_.back().T_odom_base; }
  void clear() { frames_.clear(); }

 private:
  struct Frame { double t; Eigen::Isometry3d T_odom_base; std::vector<Eigen::Vector3f> pts_odom; };
  double window_s_;
  float voxel_;
  std::deque<Frame> frames_;
};

}  // namespace superlio_loc_refine
