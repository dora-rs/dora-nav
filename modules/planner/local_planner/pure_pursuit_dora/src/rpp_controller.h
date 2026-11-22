// RppController -- Nav2 Regulated Pure Pursuit behaviour (Tracer: superlio_bringup nav2_tracer_map.yaml) plus the
// goal lifecycle that Nav2's controller_server / bt_navigator own:
//  - lookahead clamp(|v| * lookahead_time, min, max); carrot = first path point at least that far, past the nearest one
//  - rotate in place at +-rotate_to_heading_angular_vel when the carrot is more than rotate_to_heading_min_angle off
//  - v = desired, scaled down on tight curves (radius < min_radius, not below min_speed) and near the end of the path
//    (remaining < approach dist, not below min_approach_linear_velocity); w = v * curvature, |w| <= max_angular_vel;
//    never negative v
//  - stateful goal check (Nav2: against the path's last pose, which is the goal unless the planner had to move a blocked
//    goal): within xy_goal_tolerance the position latches, then turn in place to the goal heading (|e| <=
//    yaw_goal_tolerance -> SUCCEEDED; no heading in the goal -> SUCCEEDED at once)
//  - stop (goal stays ACTIVE): more than stop_zone_max_points scan points in the stop zone (Nav2 collision_monitor:
//    points inside > max_points), footprint hits a scan point within max_allowed_time_to_collision along the commanded
//    arc, no path / empty path, path older than path_timeout_s, scan older than scan_timeout_s, pose older than
//    pose_timeout_s
//  - a path for a goal id not seen yet is kept and adopted when that goal arrives (dora does not order the two)
//  - ABORTED: an error path for the current goal (planner's reason), no progress (< progress radius in the allowance)
//  - CANCELED: cancel(), or a new goal while one is active ("preempted")
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "controller_params.h"
#include "footprint.h"
#include "laser_scan.h"
#include "pose2d.h"

namespace pure_pursuit {

struct GoalEvent { std::string id, state, reason; };

class RppController {
 public:
  explicit RppController(ControllerParams p);
  void setGoal(double t, const std::string& id, double x, double y, std::optional<double> yaw);
  void setPath(double t, const std::string& goal_id, const std::vector<std::array<double, 2>>& poses, bool error,
               const std::string& reason);
  void cancel(double t, const std::string& reason);
  void onScan(double t, const nav_costmap::LaserScan& scan);
  struct Output { double v = 0, w = 0; std::vector<GoalEvent> events; std::string why; };
  // pose_t: when the pose was received (default t = fresh)
  Output update(double t, const nav_costmap::Pose2D& pose, double v_meas, std::optional<double> pose_t = std::nullopt);
  bool active() const { return state_ == "ACTIVE"; }
  bool xyReached() const { return xy_latched_; }
  const std::string& goalId() const { return id_; }

 private:
  void end(const std::string& state, const std::string& reason);
  bool collisionAhead(double v, double w) const;
  ControllerParams p_;
  std::optional<nav_costmap::Footprint> footprint_, stop_zone_;
  std::string id_, state_ = "IDLE";
  double gx_ = 0, gy_ = 0;
  std::optional<double> gyaw_;
  std::vector<std::array<double, 2>> path_;
  double path_t_ = 0;
  size_t nearest_ = 0;
  bool xy_latched_ = false;
  std::optional<double> scan_t_;
  std::vector<std::array<double, 2>> scan_pts_;
  int in_zone_ = 0;
  std::optional<nav_costmap::Pose2D> anchor_;
  double anchor_t_ = 0;
  std::vector<GoalEvent> events_;
  struct PendingPath { std::string id; std::vector<std::array<double, 2>> poses; bool error; std::string reason; double t; };
  std::optional<PendingPath> pending_path_;
};

}  // namespace pure_pursuit
