// pose_fuser: map->odom from map-localization poses (map->base_footprint at a scan time) and the odometry
// (odom->base_footprint) at the same instant; map->base_footprint = map->odom * odom->base_footprint at the odometry
// rate. No TF tree: Plan 7 design §4.1 passes frames explicitly in messages.
#ifndef POSE_FUSER_POSE_FUSER_H_
#define POSE_FUSER_POSE_FUSER_H_

#include <cstddef>
#include <deque>
#include <optional>
#include <utility>

#include <Eigen/Geometry>

namespace pose_fuser {

struct FuserOutput {
  std::optional<Eigen::Isometry3d> map_odom;   // set when map->odom was (re)computed
  std::optional<Eigen::Isometry3d> map_base;   // set for an odometry sample once map->odom is known
  bool reset = false;                          // odometry clock jumped back or restarted: history and map->odom cleared
};

class PoseFuser {
 public:
  // history_s: odometry kept for matching late map poses; max_gap_s: largest odometry gap that is interpolated;
  // restart_gap_s: an odometry gap longer than this means the odometry restarted (Super-LIO needs >= 0.8 s to
  // initialise after a crash-restart on a monotonic clock), so its new frame must not get the old map->odom
  explicit PoseFuser(double history_s = 2.0, double max_gap_s = 0.2, double restart_gap_s = 0.5);

  FuserOutput onOdom(double t, const Eigen::Isometry3d& odom_base);
  FuserOutput onMapPose(double t, const Eigen::Isometry3d& map_base);
  void reset();

  size_t dropped() const { return dropped_; }   // map poses that could not be matched to odometry

 private:
  enum class Match { kOk, kNotYet, kNever };
  Match odomAt(double t, Eigen::Isometry3d& out) const;   // interpolated odom->base at t
  void resolvePending(FuserOutput& out);

  double history_s_, max_gap_s_, restart_gap_s_;
  std::deque<std::pair<double, Eigen::Isometry3d>> odom_;      // ascending stamps
  std::deque<std::pair<double, Eigen::Isometry3d>> pending_;   // map poses newer than the newest odometry
  std::optional<Eigen::Isometry3d> map_odom_;
  size_t dropped_ = 0;
  static constexpr size_t kMaxPending = 10;
};

}  // namespace pose_fuser

#endif  // POSE_FUSER_POSE_FUSER_H_
