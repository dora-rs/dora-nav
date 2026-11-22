// ControllerParams -- the RPP controller's parameters, named after Nav2 RegulatedPurePursuitController / SimpleGoalChecker
// / SimpleProgressChecker / collision_monitor. JSON keys = field names; "footprint" / "stop_zone" are [[x,y]..] in the
// base frame. path_timeout_s / scan_timeout_s 0 = off.
#pragma once

#include <array>
#include <string>
#include <vector>

namespace pure_pursuit {

struct ControllerParams {
  double desired_linear_vel = 0.2;
  double lookahead_dist = 0.6, min_lookahead_dist = 0.3, max_lookahead_dist = 0.9, lookahead_time = 1.5;
  bool use_velocity_scaled_lookahead_dist = true;
  bool use_rotate_to_heading = true;
  double rotate_to_heading_min_angle = 0.785, rotate_to_heading_angular_vel = 0.6;
  bool use_regulated_linear_velocity_scaling = true;
  double regulated_linear_scaling_min_radius = 0.9, regulated_linear_scaling_min_speed = 0.1;
  double approach_velocity_scaling_dist = 0.6, min_approach_linear_velocity = 0.1;
  double max_angular_vel = 0.6;
  bool use_collision_detection = true;
  double max_allowed_time_to_collision = 1.0;
  double xy_goal_tolerance = 0.05, yaw_goal_tolerance = 0.1396;
  double progress_required_movement_radius = 0.3, progress_movement_time_allowance = 15.0;
  std::vector<std::array<double, 2>> footprint, stop_zone;
  int stop_zone_max_points = 3;
  double path_timeout_s = 2.5, scan_timeout_s = 1.0, pose_timeout_s = 0.5;
};

bool loadControllerParams(const std::string& path, ControllerParams& out, std::string& err);

}  // namespace pure_pursuit
