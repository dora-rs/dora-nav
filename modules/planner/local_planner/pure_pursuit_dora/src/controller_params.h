// ControllerParams -- the RPP controller's parameters, named after Nav2 RegulatedPurePursuitController / SimpleGoalChecker
// / SimpleProgressChecker / collision_monitor. JSON keys = field names; "footprint" / "stop_zone" are [[x,y]..] in the
// base frame. path_timeout_s / scan_timeout_s 0 = off.
#pragma once

#include <array>
#include <string>
#include <vector>

namespace pure_pursuit {

struct ControllerParams {
  std::string plan_input = "legacy";
  bool require_loc_status = false;
  double desired_linear_vel = 0.2;
  double lookahead_dist = 0.6, min_lookahead_dist = 0.3, max_lookahead_dist = 0.9, lookahead_time = 1.5;
  bool use_velocity_scaled_lookahead_dist = true;
  bool use_rotate_to_heading = true;
  double rotate_to_heading_min_angle = 0.785, rotate_to_heading_angular_vel = 0.6;
  bool use_regulated_linear_velocity_scaling = true;
  double regulated_linear_scaling_min_radius = 0.9, regulated_linear_scaling_min_speed = 0.1;
  double approach_velocity_scaling_dist = 0.6, min_approach_linear_velocity = 0.1;
  double max_angular_vel = 0.6;
  // Robot-profile keys; the defaults reproduce the previous behaviour exactly.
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
  // Ackermann U-turn keys (docs/superpowers/plans/2026-11-29-uturn.md; tools/profile renders them for kinematics.type
  // ackermann only; the defaults are the previous behaviour):
  // cusp_latch: once the robot is at a cusp it stays stopped there until the dwell is over (pose noise cannot take it
  //   back off the cusp into following, and the dwell does not restart)
  // cusp_standstill_vel (m/s, 0 = off): the dwell counts only while the measured |v| (pose twist) is below this, not
  //   from the first (0, 0) command; after cusp_dwell_s + standstill_timeout_s at (0, 0) without such a reading
  //   (a noisy twist) the dwell counts as done anyway
  // progress_heading_rad (rad, 0 = off): the progress checker also counts as progress the heading error to the goal
  //   shrinking by this much since its anchor (a multi-point turn barely moves in xy; a cusp passed is not progress by
  //   itself: shuttling between two cusps must still end in no_progress)
  // replan_at_cusp: at a cusp, once dwelt, ask the planner for a path from the current pose (Output::replan, the node's
  //   replan output) and hold (0, 0) until it comes (a path with this replan_seq); no answer within replan_timeout_s,
  //   or an error answer: go on along the current path. Not within replan_min_move_m of the pose of
  //   any earlier request of this goal with a heading within 0.1 rad of it (a new path that starts with a cusp at the
  //   robot; and Hybrid-A* from two nearby poses can pick opposite first moves, so replanning at every cusp could
  //   shuttle between them for ever: back at such a pose the robot drives on along the path it has)
  // final_heading_replans (0 = off): with final_heading_in_place false, xy reached but the heading off -> stop, ask for
  //   a new path from there (up to this many times per goal) instead of ABORTED "final_heading" at once
  // publish_phase (node only): send the phase (the Output's why: follow, cusp_stop, replan_wait, collision_stop ...)
  //   on the phase output when it changes during a goal, for nav_logger (the dataflow must declare the output)
  bool publish_phase = false;
  bool cusp_latch = false;
  double cusp_standstill_vel = 0.0, standstill_timeout_s = 2.0, progress_heading_rad = 0.0;
  bool replan_at_cusp = false;
  double replan_timeout_s = 3.0, replan_min_move_m = 0.05;
  int final_heading_replans = 0;
  // carrot_extend (Ackermann, default off; docs/superpowers/plans/2026-11-29-uturn.md "近目标短动作"): when the whole
  //   rest of the current segment lies within the lookahead, the carrot is not the segment's end but the point where
  //   the line through that end along the path's direction into it leaves the lookahead circle (Nav2 RPP's
  //   interpolation past the goal). The curvature then aims at the end's heading and stays bounded near a cusp or the
  //   goal; with the carrot on the end, 2 * lateral / d^2 with d -> 0 turned a few cm of pose noise into lock-to-lock
  //   steering on the short segments 0.2-0.5 m from the goal. Cusp / goal detection and the slowdown still use the end
  bool carrot_extend = false;
  // feedback_tracking (Ackermann, default off): steer each direction segment by rear-wheel feedback (Samson; Paden et
  //   al. 2016, V.B.1) instead of the carrot: curvature = the path's curvature (feedforward, ahead by
  //   feedback_preview_s of travel) - feedback_k_heading * dir * heading error - feedback_k_lateral * lateral error,
  //   all measured against the path's tangent at the robot's projection on the segment (past the segment's end: its
  //   last tangent, straight on). It tracks the planned heading as well as the position; pure pursuit only the
  //   position, which on the short segments near the goal turned half of the planned heading change (the car arrives
  //   at each cusp heading wrong, and the replanned path asks for the same turn again).
  bool feedback_tracking = false;
  double feedback_k_heading = 3.0, feedback_k_lateral = 4.0, feedback_preview_s = 0.4;
  bool use_collision_detection = true;
  double max_allowed_time_to_collision = 1.0;
  double xy_goal_tolerance = 0.05, yaw_goal_tolerance = 0.1396;
  double progress_required_movement_radius = 0.3, progress_movement_time_allowance = 15.0;
  std::vector<std::array<double, 2>> footprint, stop_zone;
  // self_filter ([[x,y]..] in the base frame, empty = off): scan points strictly inside it are the robot's own body and
  // count for neither the stop zone nor the collision-ahead sweep. tools/profile renders it (the footprint grown by
  // obstacles.self_filter_margin, the same polygon cloud_to_scan drops points in) only when the profile sets that key:
  // a second line of defence for a scan that did not come through cloud_to_scan's self-filter.
  std::vector<std::array<double, 2>> self_filter;
  int stop_zone_max_points = 3;
  double path_timeout_s = 2.5, scan_timeout_s = 1.0, pose_timeout_s = 0.5;
};

bool loadControllerParams(const std::string& path, ControllerParams& out, std::string& err);

}  // namespace pure_pursuit
