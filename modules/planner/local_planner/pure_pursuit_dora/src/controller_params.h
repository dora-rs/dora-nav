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
  // Robot-profile keys; the defaults reproduce the previous behaviour exactly (Tracer behaviour unchanged).
  // min_linear_vel (m/s, default 0 = off): floor for a forward speed that is about to be commanded (v > 0, after the
  //   curvature / approach scaling), never above desired_linear_vel. Zero-speed outputs (rotate, final heading, stop,
  //   failure) stay 0.
  // final_heading_min_angular_vel (rad/s, default 0.15) and final_heading_gain (1/s, default 1.5): the in-place turn at
  //   the goal commands min(rotate_to_heading_angular_vel, max(final_heading_min_angular_vel, final_heading_gain * |yaw error|)).
  double min_linear_vel = 0.0;
  double final_heading_min_angular_vel = 0.15, final_heading_gain = 1.5;
  // Ackermann keys (rendered by tools/profile for kinematics.type ackermann only, never in the module default; the
  // defaults are the previous behaviour, rpp_controller.h):
  // allow_reversing: follow the path's direction segments (dir -1 = reverse), stop and dwell at each cusp
  // max_reverse_vel (m/s): reverse speed cap, v >= -max_reverse_vel
  // max_curvature (1/m, 0 = off): |w / v| cap, 1 / minimum turning radius
  // cusp_dwell_s, cusp_tolerance (m): at zero speed this long within this distance of a cusp before driving the next
  //   segment (0.03: a wider tolerance stops short of every cusp and starts the next segment off the path; passing a
  //   cusp is caught by the overshoot check)
  // final_heading_in_place false: no turn in place at the goal; out of yaw_goal_tolerance there -> ABORTED
  //   "final_heading"
  bool allow_reversing = false;
  double max_reverse_vel = 0.0, max_curvature = 0.0;
  double cusp_dwell_s = 0.5, cusp_tolerance = 0.03;
  bool final_heading_in_place = true;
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
