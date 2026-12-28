// RppController -- Nav2 Regulated Pure Pursuit behaviour (the original Nav2 setup's parameters) plus the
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
// Ackermann mode (allow_reversing; tools/profile renders it for kinematics.type ackermann together with
// max_reverse_vel, max_curvature = 1 / R_min, use_rotate_to_heading false, final_heading_in_place false). Without it
// all of the above is unchanged.
//  - the path is cut into direction segments where its dir changes (a pose's dir is the direction driven to reach it,
//    so a cusp is the last pose of one segment and the first of the next; no dir = forward). Nearest point, carrot and
//    the approach slowdown use the current segment only: the carrot never crosses a cusp, the robot slows into it
//  - v = dir * speed in [-max_reverse_vel, desired_linear_vel] (min_linear_vel floors |v|); w = v * kappa with
//    |kappa| <= max_curvature; |w| over max_angular_vel scales v and w together (same curvature). use_rotate_to_heading
//    is not used (as in Nav2, reversing excludes it): a following command with v == 0 has w == 0
//  - at the end of a segment that is not the last (within cusp_tolerance, default 0.03 m, or past it: nearest pose =
//    the end and the robot beyond the end's normal, where driving on only takes it further away) output (0, 0); after
//    cusp_dwell_s at zero go on to the next segment, passing over those whose end the robot already is within
//    cusp_tolerance of (the last one is left to the goal checker). Past the end of the last segment: hold (0, 0)
//    ("overshot")
//  - the direction of travel never changes before cusp_dwell_s at zero, also when a replanned path starts the other way
//  - the goal checker arms on the last segment only, once the nearest pose is within a lookahead of its end along the
//    path (a U-turn path ends where the robot starts, after several segments or one loop; a multi-point turn can pass
//    its end point), and not before a path arrives. The nearest pose is searched within twice the longest lookahead
//    past the last one, so it cannot jump to a later part of the path that runs beside the robot. The same path sent
//    again keeps the place along it
//  - collisionAhead follows the sign of v (reversing sweeps backwards); the stop zone all round is unchanged
//  - U-turn keys (controller_params.h, default off): cusp_latch holds a reached cusp until the dwell is over;
//    cusp_standstill_vel counts the dwell from the measured standstill; progress_heading_rad lets the heading error to
//    the goal shrinking count as progress; replan_at_cusp asks the planner for a path from the pose at a cusp once
//    dwelt (not again at a pose of an earlier request: no shuttling between two plans); stopped at a cusp within the
//    goal tolerance (xy to the path's end, the goal heading) it is SUCCEEDED there (Output::replan {goal_id, seq, reason "cusp"}) and holds (0, 0) ("replan_wait")
//    until the path with that replan_seq comes, then drives it from its start; an error answer or none within
//    replan_timeout_s: on along the current path (an error answer never ends the goal)
//  - carrot_extend (default off): the rest of the segment within the lookahead -> the carrot goes on past its end along
//    the path's direction into the end, onto the lookahead circle (extendedCarrot); the cusp / goal checks do not change
// final_heading_in_place false: with the position latched, SUCCEEDED within yaw_goal_tolerance, else ABORTED
// "final_heading" (no turn in place); with final_heading_replans N > 0 the first N times it stops instead
// ("final_heading_stop", until dwelt) and asks for a path from there (reason "final_heading"), the goal check
// starting over on it; an error answer, none in time, or N used up: ABORTED "final_heading". max_curvature > 0 clamps kappa in the Ackermann mode only (the differential path
// never reads it; default 0 = off).
#pragma once
#include "dora_nav/execution_contract.hpp"

#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "controller_params.h"
#include "plan_inbox.h"
#include "footprint.h"
#include "laser_scan.h"
#include "pose2d.h"

namespace pure_pursuit {

struct GoalEvent { std::string id, state, reason; nlohmann::json execution; nlohmann::json result; nlohmann::json arrival; };
// Ackermann: ask the planner for a new path from the current pose; its answer is the path carrying replan_seq == seq
struct ReplanRequest { std::string goal_id; int seq = 0; std::string reason; };

class RppController {
 public:
  explicit RppController(ControllerParams p);
  bool setGoal(double t, const std::string& id, double x, double y, std::optional<double> yaw, const nlohmann::json& execution = {});
  // dirs: per pose +1 forward / -1 reverse (the direction driven to reach it); empty = all forward
  void setPath(double t, const std::string& goal_id, const std::vector<std::array<double, 2>>& poses, bool error,
               const std::string& reason, const std::vector<int>& dirs = {}, int replan_seq = -1, const nlohmann::json& execution = {});
  // goal_id "" (the gate's own cancels): the active goal; else only if the active goal is goal_id or a resend of it
  void cancel(double t, const std::string& reason, const std::string& goal_id = "", const nlohmann::json& execution = {});
  void onPlan(double t, const std::string& port, const nlohmann::json& msg) {
    plans_.receive(t, port, msg, p_);
  }
  void invalidatePlan() { plans_.invalidate(); }
  void loseLocalization() { plans_.loseLocalization(); }
  bool acceptPose(const nlohmann::json& header) { return plans_.acceptPose(header); }
  void onScan(double t, const nav_costmap::LaserScan& scan);
  struct Output { double v = 0, w = 0; std::vector<GoalEvent> events; std::string why; std::optional<ReplanRequest> replan; nlohmann::json execution; };
  // pose_t: when the pose was received (default t = fresh)
  Output update(double t, const nav_costmap::Pose2D& pose, double v_meas, std::optional<double> pose_t = std::nullopt);
  const nlohmann::json& executionContext() const {return execution_;}
  Output rejectPose(double t,const std::string& reason);
  bool active() const { return state_ == "ACTIVE"; }
  bool xyReached() const { return xy_latched_; }
  const std::string& goalId() const { return id_; }
  int replanRequests() const { return replan_seq_; }  // replan requests so far (all goals)

 private:
  dora_nav::execution::GoalGuard execution_goals_;
  nlohmann::json execution_;
  void end(const std::string& state, const std::string& reason);
  bool collisionAhead(double v, double w) const;
  // Ackermann mode
  struct Segment { size_t begin, end; int dir; };  // path_[begin..end] driven in dir; begin = the previous one's cusp
  struct Command { double v = 0, w = 0; const char* why = ""; bool drive = false; };  // drive false: stop for `why`
  void buildSegments(const std::vector<int>& dirs);
  double nearestOnSegment(const nav_costmap::Pose2D& pose);  // moves nearest_ along segs_[seg_] (windowed); distance
  bool pastSegmentEnd(const nav_costmap::Pose2D& pose) const;
  const char* trackSegments(double t, const nav_costmap::Pose2D& pose);  // cusp stop / next segment; a hold reason
  Command followSegment(double t, const nav_costmap::Pose2D& pose, double v_meas);
  bool goalCheckArmed(double v_meas) const;
  // SDK goals: also within xy_goal_tolerance of the requested goal (the SDK checks the reported pose against it)
  bool requestedGoalReached(const nav_costmap::Pose2D& pose) const;
  double feedbackCurvature(const Segment& seg, const nav_costmap::Pose2D& pose, double v_meas) const;
  std::array<double, 2> extendedCarrot(const Segment& seg, const nav_costmap::Pose2D& pose, double L) const;
  double lookahead(double v_meas) const;
  double hop(size_t i) const { return std::hypot(path_[i][0] - path_[i - 1][0], path_[i][1] - path_[i - 1][1]); }
  bool dwelt(double t) const;
  bool wantReplan(const nav_costmap::Pose2D& pose) const;
  void requestReplan(double t, const char* reason);
  void replanFailed();
  void noteCommand(double t, double v);
  ControllerParams p_;
  PlanInbox plans_;
  uint64_t installed_plan_ = 0;
  std::optional<nav_costmap::Footprint> footprint_, stop_zone_, self_filter_;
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
  struct PendingPath {
    std::string id; std::vector<std::array<double, 2>> poses; bool error; std::string reason; double t;
    std::vector<int> dirs; nlohmann::json execution;
  };
  std::optional<PendingPath> pending_path_;
  std::vector<int> dirs_;
  std::vector<Segment> segs_;
  std::vector<double> kpiece_;  // feedback_tracking: curvature of the piece path_[i - 1] -> path_[i]
  size_t seg_ = 0;
  int last_dir_ = 0;                  // sign of the last non-zero v commanded (kept across paths and goals)
  std::optional<double> zero_since_;  // (0, 0) commanded since then
  // U-turn keys
  bool cusp_latched_ = false;
  std::optional<double> still_since_;  // |v_meas| < cusp_standstill_vel since then
  struct PendingReplan { int seq; double t; std::string reason; };
  std::optional<PendingReplan> replan_;
  std::optional<ReplanRequest> replan_out_;           // to go out with the next Output
  int replan_seq_ = 0;                                 // the last request's number (never reused)
  std::vector<nav_costmap::Pose2D> replan_poses_;     // where this goal's requests were made
  int fh_replans_ = 0;
  double anchor_herr_ = 0;                             // the anchor's heading error to the goal
  nav_costmap::Pose2D last_pose_{0, 0, 0};
};

// id is goal_id itself or a goal_resume resend of it (<goal_id>-r<n>); as nav_command.same_goal (docs/NAV_API.md).
bool sameGoal(const std::string& id, const std::string& goal_id);

}  // namespace pure_pursuit
