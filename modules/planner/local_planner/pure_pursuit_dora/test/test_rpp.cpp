// RppController: Nav2 Regulated Pure Pursuit behaviour with the Tracer parameters, a stateful goal checker, the
// collision stop zone / collision-ahead check on the scan, and the goal lifecycle (goal_status events).
#include <cmath>
#include <functional>
#include <vector>

#include <gtest/gtest.h>

#include "controller_params.h"
#include "rpp_controller.h"

using namespace pure_pursuit;
using nav_costmap::LaserScan;
using nav_costmap::Pose2D;
using Path = std::vector<std::array<double, 2>>;

namespace {
double deg(double d) { return d * M_PI / 180.0; }
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
ControllerParams tracer() {
  ControllerParams p; std::string err;
  // the Tracer Mini's config of Plan 7 M4 (now rendered by tools/profile; this copy is the golden file)
  EXPECT_TRUE(loadControllerParams(
      std::string(PURE_PURSUIT_DIR) + "/../../../../tests/golden/tracer_mini/pure_pursuit_tracer.json", p, err)) << err;
  return p;
}
Path line(double x0, double y0, double x1, double y1, double step = 0.1) {
  Path p; const double L = std::hypot(x1 - x0, y1 - y0); const int n = static_cast<int>(std::ceil(L / step));
  for (int i = 0; i <= n; ++i) p.push_back({x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n});
  return p;
}
LaserScan scanOf(const std::vector<std::array<double, 2>>& pts) {  // one beam per point (base frame), 0.25 deg bins
  LaserScan s; s.angle_min = static_cast<float>(-M_PI); s.angle_increment = static_cast<float>(deg(0.25));
  s.range_min = 0.15f; s.range_max = 8.0f;
  s.ranges.assign(static_cast<size_t>(std::ceil(2 * M_PI / s.angle_increment)), std::numeric_limits<float>::infinity());
  for (const auto& p : pts) {
    const size_t k = static_cast<size_t>((std::atan2(p[1], p[0]) + M_PI) / s.angle_increment);
    s.ranges[k] = static_cast<float>(std::hypot(p[0], p[1]));
  }
  return s;
}
struct Run { Pose2D pose; std::vector<GoalEvent> events; double max_v = 0, min_v = 1e9, max_w = 0; double t = 0; };
// Closed loop with a unicycle at 20 Hz; the path is re-sent every second like the planner; an empty scan every 0.1 s.
Run loop(RppController& c, Pose2D pose, const Path& path, const std::string& id, double seconds,
         const std::function<void(double, RppController&)>& hook = nullptr) {
  Run r; double v = 0;
  for (int k = 0; k * 0.05 <= seconds + 1e-9; ++k) {
    const double t = k * 0.05;
    if (k % 20 == 0) c.setPath(t, id, path, false, "");
    if (k % 2 == 0) c.onScan(t, scanOf({}));
    if (hook) hook(t, c);
    const auto o = c.update(t, pose, v);
    for (const auto& e : o.events) r.events.push_back(e);
    r.max_v = std::max(r.max_v, o.v); r.min_v = std::min(r.min_v, o.v); r.max_w = std::max(r.max_w, std::fabs(o.w));
    v = o.v;
    pose.x += o.v * 0.05 * std::cos(pose.yaw); pose.y += o.v * 0.05 * std::sin(pose.yaw); pose.yaw = wrap(pose.yaw + o.w * 0.05);
    r.t = t;
    if (!r.events.empty() && r.events.back().state != "ACTIVE") break;
  }
  r.pose = pose;
  return r;
}
bool hasEvent(const Run& r, const std::string& state) {
  for (const auto& e : r.events) if (e.state == state) return true;
  return false;
}
}  // namespace

TEST(Rpp, ReachesGoalWithin5cmStraight) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  const auto r = loop(c, {0, 0, 0}, line(0, 0, 2, 0), "g1", 30);
  ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));
  EXPECT_LE(std::hypot(r.pose.x - 2.0, r.pose.y), 0.05);
  EXPECT_LE(std::fabs(r.pose.yaw), deg(8));
}

TEST(Rpp, ReachesFinalHeading) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 1.5, 0.5, deg(90));
  const auto r = loop(c, {0, 0, 0}, line(0, 0, 1.5, 0.5), "g1", 40);
  ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));
  EXPECT_LE(std::hypot(r.pose.x - 1.5, r.pose.y - 0.5), 0.05);
  EXPECT_LE(std::fabs(wrap(r.pose.yaw - deg(90))), deg(8));
}

TEST(Rpp, RotatesInPlaceWhenCarrotBehind) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, ""); c.onScan(0.0, scanOf({}));
  const auto o = c.update(0.0, {0, 0, M_PI}, 0.0);
  EXPECT_EQ(o.v, 0.0); EXPECT_NEAR(std::fabs(o.w), 0.6, 1e-9);
}

TEST(Rpp, NeverReverses) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  const auto r = loop(c, {0, 0, M_PI}, line(0, 0, 2, 0), "g1", 40);
  EXPECT_GE(r.min_v, 0.0);
  EXPECT_TRUE(hasEvent(r, "SUCCEEDED"));
}

TEST(Rpp, CapsSpeeds) {
  RppController c(tracer());
  Path p = line(0, 0, 1.5, 0); const Path up = line(1.5, 0, 1.5, 1.5);
  p.insert(p.end(), up.begin() + 1, up.end());
  c.setGoal(0.0, "g1", 1.5, 1.5, deg(90));
  const auto r = loop(c, {0, 0, 0}, p, "g1", 60);
  EXPECT_LE(r.max_v, 0.2 + 1e-9); EXPECT_LE(r.max_w, 0.6 + 1e-9);
  EXPECT_TRUE(hasEvent(r, "SUCCEEDED"));
}

TEST(Rpp, SlowsOnTightCurve) {  // radius 0.45 m < min_radius 0.9 -> 0.2 * 0.45 / 0.9 = 0.1
  RppController c(tracer());
  Path arc;
  for (int i = 0; i <= 60; ++i) { const double a = i * deg(3); arc.push_back({0.45 * std::sin(a), 0.45 - 0.45 * std::cos(a)}); }
  c.setGoal(0.0, "g1", arc.back()[0], arc.back()[1], std::nullopt);
  c.setPath(0.0, "g1", arc, false, ""); c.onScan(0.0, scanOf({}));
  const auto o = c.update(0.0, {0, 0, 0}, 0.2);
  EXPECT_NEAR(o.v, 0.1, 0.01);
}

TEST(Rpp, ErrorPathAborts) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  c.setPath(0.1, "g1", {}, true, "no_path"); c.onScan(0.1, scanOf({}));
  const auto o = c.update(0.1, {0, 0, 0}, 0.0);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0);
  ASSERT_FALSE(o.events.empty());
  EXPECT_EQ(o.events.back().state, "ABORTED"); EXPECT_EQ(o.events.back().reason, "no_path"); EXPECT_EQ(o.events.back().id, "g1");
}

TEST(Rpp, EmptyPathStops) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, ""); c.onScan(0.0, scanOf({}));
  EXPECT_GT(c.update(0.0, {0, 0, 0}, 0.0).v, 0.0);
  c.setPath(0.05, "g1", {}, false, "");
  const auto o = c.update(0.05, {0.01, 0, 0}, 0.2);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0);
}

TEST(Rpp, StalePathStops) {  // the planner went silent: do not drive a path older than path_timeout_s (2.5 s)
  RppController c(tracer());
  c.setGoal(0.0, "g1", 3.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 3, 0), false, "");
  c.onScan(2.9, scanOf({}));
  EXPECT_GT(c.update(2.4, {0.4, 0, 0}, 0.2).v, 0.0);
  const auto o = c.update(2.9, {0.5, 0, 0}, 0.2);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.why, "stale_path");
}

TEST(Rpp, StaleScanStops) {  // collision_monitor source_timeout 1.0 s: no fresh scan, no motion
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, ""); c.onScan(0.0, scanOf({}));
  EXPECT_GT(c.update(0.5, {0, 0, 0}, 0.0).v, 0.0);
  const auto o = c.update(1.1, {0, 0, 0}, 0.0);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.why, "scan_stale");
}

TEST(Rpp, PathForOtherGoalIgnored) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.onScan(0.0, scanOf({}));
  c.setPath(0.0, "old", line(0, 0, 2, 0), false, "");
  EXPECT_EQ(c.update(0.0, {0, 0, 0}, 0.0).v, 0.0);
  c.setPath(0.1, "old", {}, true, "no_path");
  const auto o = c.update(0.1, {0, 0, 0}, 0.0);
  for (const auto& e : o.events) EXPECT_NE(e.state, "ABORTED");
}

TEST(Rpp, CancelStops) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, ""); c.onScan(0.0, scanOf({}));
  EXPECT_GT(c.update(0.0, {0, 0, 0}, 0.0).v, 0.0);
  c.cancel(0.05, "loc_lost");
  const auto o = c.update(0.05, {0.01, 0, 0}, 0.2);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0);
  ASSERT_FALSE(o.events.empty()); EXPECT_EQ(o.events.back().state, "CANCELED"); EXPECT_EQ(o.events.back().reason, "loc_lost");
}

TEST(Rpp, CancelDuringFinalRotationStops) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 1.0, 0.0, deg(120));
  Pose2D pose{0, 0, 0}; double v = 0; const Path path = line(0, 0, 1, 0);
  bool succeeded = false; double t = 0;
  for (int k = 0; k < 800 && !c.xyReached(); ++k) {  // drive until the position latches; the heading is still ~0
    t = k * 0.05;
    if (k % 20 == 0) c.setPath(t, "g1", path, false, "");
    if (k % 2 == 0) c.onScan(t, scanOf({}));
    const auto o = c.update(t, pose, v);
    for (const auto& e : o.events) succeeded |= e.state == "SUCCEEDED";
    v = o.v; pose.x += o.v * 0.05 * std::cos(pose.yaw); pose.y += o.v * 0.05 * std::sin(pose.yaw); pose.yaw = wrap(pose.yaw + o.w * 0.05);
  }
  ASSERT_TRUE(c.xyReached()); ASSERT_FALSE(succeeded);
  c.onScan(t + 0.05, scanOf({}));
  const auto turning = c.update(t + 0.05, pose, 0.0);
  ASSERT_GT(std::fabs(turning.w), 0.1);  // turning in place towards 120 deg
  ASSERT_GT(std::fabs(wrap(deg(120) - pose.yaw)), deg(30));
  c.cancel(t + 0.1, "user");
  const auto o = c.update(t + 0.1, pose, 0.0);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0);
  ASSERT_EQ(o.events.size(), 1u);
  EXPECT_EQ(o.events[0].state, "CANCELED"); EXPECT_EQ(o.events[0].reason, "user");
}

TEST(Rpp, NewGoalPreemptsOld) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.update(0.0, {0, 0, 0}, 0.0);
  c.setGoal(1.0, "g2", 0.0, 2.0, std::nullopt);
  const auto o = c.update(1.0, {0, 0, 0}, 0.0);
  ASSERT_EQ(o.events.size(), 2u);
  EXPECT_EQ(o.events[0].id, "g1"); EXPECT_EQ(o.events[0].state, "CANCELED"); EXPECT_EQ(o.events[0].reason, "preempted");
  EXPECT_EQ(o.events[1].id, "g2"); EXPECT_EQ(o.events[1].state, "ACTIVE");
}

TEST(Rpp, CollisionStopZoneStopsAboveMaxPoints) {  // Nav2 Humble: stop when points inside > max_points (3)
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, "");
  c.onScan(0.0, scanOf({{-0.35, 0.25}, {-0.35, -0.25}, {-0.38, 0.01}}));  // three points in the zone, behind
  EXPECT_GT(c.update(0.0, {0, 0, 0}, 0.0).v, 0.0);
  c.onScan(0.05, scanOf({{-0.35, 0.25}, {-0.35, -0.25}, {-0.38, 0.01}, {-0.38, -0.12}}));
  const auto o = c.update(0.05, {0, 0, 0}, 0.0);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0); EXPECT_EQ(o.why, "collision_stop");
}

TEST(Rpp, CollisionAheadStops) {  // 0.25 m ahead: outside the stop zone, inside the 1.0 s sweep at 0.2 m/s
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, "");
  c.onScan(0.0, scanOf({{0.25, 0.0}}));
  const auto o = c.update(0.0, {0, 0, 0}, 0.2);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.why, "collision_ahead");
}

TEST(Rpp, NoProgressAbortsAfter15s) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  std::string last;
  for (int k = 0; k <= 320; ++k) {  // the robot does not move (held by the gate, say)
    const double t = k * 0.05;
    if (k % 20 == 0) c.setPath(t, "g1", line(0, 0, 2, 0), false, "");
    if (k % 2 == 0) c.onScan(t, scanOf({}));
    for (const auto& e : c.update(t, {0, 0, 0}, 0.0).events) last = e.state + ":" + e.reason + "@" + std::to_string(t);
  }
  EXPECT_EQ(last.substr(0, last.find('@')), "ABORTED:no_progress");
  EXPECT_NEAR(std::stod(last.substr(last.find('@') + 1)), 15.0, 0.1);
}

TEST(Rpp, StalePoseStops) {  // a frozen pose (pose_fuser hung) must not be driven on: pose_timeout_s (Tracer 0.5 s)
  RppController c(tracer());
  c.setGoal(0.0, "g1", 3.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 3, 0), false, ""); c.onScan(0.6, scanOf({}));
  EXPECT_GT(c.update(0.4, {0, 0, 0}, 0.0, 0.0).v, 0.0);
  const auto o = c.update(0.6, {0, 0, 0}, 0.2, 0.0);  // last pose received at 0.0
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0); EXPECT_EQ(o.why, "stale_pose");
}

TEST(Rpp, SucceedsAtSnappedPathEnd) {  // the planner moved a blocked goal: the path's end is the target (Nav2 end_pose_)
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  const auto r = loop(c, {0, 0, 0}, line(0, 0, 1.9, 0), "g1", 40);
  ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));
  EXPECT_LE(std::hypot(r.pose.x - 1.9, r.pose.y), 0.05);
}

TEST(Rpp, PathBeforeGoalIsKept) {  // dora does not order a planner's path and the goal: a path for an unseen id waits
  RppController c(tracer());
  c.onScan(0.0, scanOf({}));
  c.setPath(0.0, "g1", line(0, 0, 2, 0), false, "");
  c.setGoal(0.01, "g1", 2.0, 0.0, 0.0);
  EXPECT_GT(c.update(0.05, {0, 0, 0}, 0.0).v, 0.0);
}

TEST(ControllerParams, DefaultKeepsLegacyNumbers) {
  ControllerParams p; std::string err;
  ASSERT_TRUE(loadControllerParams(std::string(PURE_PURSUIT_DIR) + "/config/pure_pursuit_default.json", p, err)) << err;
  EXPECT_DOUBLE_EQ(p.xy_goal_tolerance, 0.40); EXPECT_DOUBLE_EQ(p.desired_linear_vel, 0.18);
  EXPECT_DOUBLE_EQ(p.max_angular_vel, 0.8); EXPECT_NEAR(p.rotate_to_heading_min_angle, deg(45), 1e-9);
  EXPECT_NEAR(p.yaw_goal_tolerance, deg(5), 1e-9); EXPECT_DOUBLE_EQ(p.regulated_linear_scaling_min_speed, 0.08);
  EXPECT_FALSE(p.use_collision_detection); EXPECT_DOUBLE_EQ(p.path_timeout_s, 0.0); EXPECT_DOUBLE_EQ(p.scan_timeout_s, 0.0);
  EXPECT_DOUBLE_EQ(p.pose_timeout_s, 1.0);
  const auto t = tracer();
  EXPECT_DOUBLE_EQ(t.xy_goal_tolerance, 0.05); EXPECT_DOUBLE_EQ(t.yaw_goal_tolerance, 0.1396);
  EXPECT_DOUBLE_EQ(t.desired_linear_vel, 0.2); EXPECT_EQ(t.stop_zone.size(), 4u); EXPECT_EQ(t.footprint.size(), 4u);
  EXPECT_DOUBLE_EQ(t.pose_timeout_s, 0.5); EXPECT_EQ(t.stop_zone_max_points, 3);
}

// --- robot profile: min_linear_vel and the final-heading constants are parameters (defaults = the old literals) ---
namespace {
// Straight path 0..1 m, goal (1,0): at x = 0.9 the approach scaling (remaining 0.1 m < 0.6 m) drops v to 0.1.
RppController::Output approachStep(const ControllerParams& p) {
  RppController c(p);
  c.setGoal(0.0, "g1", 1.0, 0.0, std::nullopt);
  c.setPath(0.0, "g1", line(0, 0, 1, 0), false, ""); c.onScan(0.0, scanOf({}));
  return c.update(0.0, {0.9, 0, 0}, 0.1);
}
// Goal at the origin with heading 0; the pose sits on the path end but is rotated by `e` rad, so only final_heading is left.
// yaw_goal_tolerance is tightened to 0.01 so that small errors (where the floor applies) still turn.
RppController::Output finalHeadingStep(ControllerParams p, double e) {
  p.yaw_goal_tolerance = 0.01;
  RppController c(p);
  c.setGoal(0.0, "g1", 0.0, 0.0, 0.0);
  c.setPath(0.0, "g1", {{0.0, 0.0}, {0.01, 0.0}}, false, "");  // path end (Nav2 end_pose_) is within xy tolerance
  c.onScan(0.0, scanOf({}));
  return c.update(0.0, {0, 0, -e}, 0.0);
}
}  // namespace

TEST(RppProfile, MinLinearVelFloorsForwardSpeed) {
  auto p = tracer();
  EXPECT_NEAR(approachStep(p).v, 0.1, 1e-9);   // baseline: min_approach_linear_velocity
  p.min_linear_vel = 0.2;
  EXPECT_DOUBLE_EQ(approachStep(p).v, 0.2);
}

TEST(RppProfile, MinLinearVelNeverExceedsDesired) {
  auto p = tracer();
  p.min_linear_vel = 0.5;                       // above desired_linear_vel 0.2
  EXPECT_DOUBLE_EQ(approachStep(p).v, 0.2);
}

TEST(RppProfile, MinLinearVelKeepsStopsAtZero) {
  auto p = tracer();
  p.min_linear_vel = 0.2;
  {  // rotate_to_heading
    RppController c(p);
    c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, ""); c.onScan(0.0, scanOf({}));
    const auto o = c.update(0.0, {0, 0, M_PI}, 0.0);
    EXPECT_EQ(o.v, 0.0); EXPECT_NEAR(std::fabs(o.w), 0.6, 1e-9);
  }
  {  // final_heading
    const auto o = finalHeadingStep(p, 0.5);
    EXPECT_EQ(o.v, 0.0); EXPECT_GT(std::fabs(o.w), 0.0);
  }
  {  // arrived (xy and yaw within tolerance)
    RppController c(p);
    c.setGoal(0.0, "g1", 1.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 1, 0), false, ""); c.onScan(0.0, scanOf({}));
    const auto o = c.update(0.0, {1.0, 0, 0}, 0.0);
    EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0);
  }
  {  // no scan, stale path -> failure stops
    RppController c(p);
    c.setGoal(0.0, "g1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1", line(0, 0, 2, 0), false, "");
    const auto o = c.update(0.0, {0, 0, 0}, 0.0);   // scan never arrived
    EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0);
  }
}

TEST(RppProfile, FinalHeadingConstantsFromParams) {
  auto p = tracer();
  p.final_heading_min_angular_vel = 0.3;        // 1.5 * 0.05 = 0.075 -> floor 0.3
  const auto o = finalHeadingStep(p, 0.05);
  EXPECT_EQ(o.v, 0.0); EXPECT_DOUBLE_EQ(std::fabs(o.w), 0.3);
  p = tracer(); p.final_heading_gain = 2.0;     // 2.0 * 0.2 = 0.4 (floor 0.15, cap 0.6)
  EXPECT_NEAR(std::fabs(finalHeadingStep(p, 0.2).w), 0.4, 1e-9);
}

TEST(RppProfile, DefaultsUnchanged) {
  const auto p = tracer();
  EXPECT_DOUBLE_EQ(p.min_linear_vel, 0.0);
  EXPECT_DOUBLE_EQ(p.final_heading_min_angular_vel, 0.15);
  EXPECT_DOUBLE_EQ(p.final_heading_gain, 1.5);
  ControllerParams d; std::string err;
  ASSERT_TRUE(loadControllerParams(std::string(PURE_PURSUIT_DIR) + "/config/pure_pursuit_default.json", d, err)) << err;
  EXPECT_DOUBLE_EQ(d.min_linear_vel, 0.0);
  EXPECT_DOUBLE_EQ(d.final_heading_min_angular_vel, 0.15); EXPECT_DOUBLE_EQ(d.final_heading_gain, 1.5);
  // the old scenarios, single steps with the original literals: v 0.1 on approach, w = max(0.15, 1.5 |e|) capped 0.6
  EXPECT_NEAR(approachStep(p).v, 0.1, 1e-9);
  EXPECT_NEAR(std::fabs(finalHeadingStep(p, 0.05).w), 0.15, 1e-9);
  EXPECT_NEAR(std::fabs(finalHeadingStep(p, 0.2).w), 0.3, 1e-9);
  EXPECT_NEAR(std::fabs(finalHeadingStep(p, 0.5).w), 0.6, 1e-9);
  // the closed loops of the existing tests are bit-identical with the new keys spelled out at their defaults
  auto q = p; q.min_linear_vel = 0.0; q.final_heading_min_angular_vel = 0.15; q.final_heading_gain = 1.5;
  RppController a(p), b(q);
  a.setGoal(0.0, "g1", 1.5, 0.5, deg(90)); b.setGoal(0.0, "g1", 1.5, 0.5, deg(90));
  const auto ra = loop(a, {0, 0, 0}, line(0, 0, 1.5, 0.5), "g1", 40);
  const auto rb = loop(b, {0, 0, 0}, line(0, 0, 1.5, 0.5), "g1", 40);
  EXPECT_EQ(ra.pose.x, rb.pose.x); EXPECT_EQ(ra.pose.y, rb.pose.y); EXPECT_EQ(ra.pose.yaw, rb.pose.yaw); EXPECT_EQ(ra.t, rb.t);
}
