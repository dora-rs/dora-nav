// RppController: Nav2 Regulated Pure Pursuit behaviour with the Tracer parameters, a stateful goal checker, the
// collision stop zone / collision-ahead check on the scan, and the goal lifecycle (goal_status events).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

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

// --- Ackermann mode (allow_reversing): direction segments, cusp stops, curvature limit, no turn in place ---
namespace {
// the golden Tracer parameters with the keys tools/profile renders for an Ackermann robot (R_min 1.9 m, reverse 0.2 m/s)
ControllerParams ackermann() {
  auto p = tracer();
  p.allow_reversing = true; p.max_reverse_vel = 0.2; p.max_curvature = 1.0 / 1.9;
  p.use_rotate_to_heading = false; p.final_heading_in_place = false; p.desired_linear_vel = 0.3;
  return p;
}
struct DirPath { Path poses; std::vector<int> dirs; };
// straight legs {x, y, dir} from (x0, y0) with 0.1 m poses; as in the Hybrid-A* planner's paths a pose's dir is the
// direction driven to reach it (a cusp is the last pose of its leg) and the first pose carries the first leg's dir
DirPath legs(double x0, double y0, const std::vector<std::array<double, 3>>& to) {
  DirPath p{{{x0, y0}}, {to.empty() ? 1 : static_cast<int>(to[0][2])}};
  for (const auto& l : to) {
    const Path seg = line(p.poses.back()[0], p.poses.back()[1], l[0], l[1]);
    for (size_t i = 1; i < seg.size(); ++i) { p.poses.push_back(seg[i]); p.dirs.push_back(static_cast<int>(l[2])); }
  }
  return p;
}
struct Step { double t, v, w; std::string why; };
struct AckRun { Pose2D pose; std::vector<GoalEvent> events; std::vector<Step> steps; };
// Closed loop at 20 Hz with a bicycle model: the command's w / v is clamped to 1 / 1.9 m first (no turn at v = 0), then
// x' = v cos(yaw), y' = v sin(yaw), yaw' = v * kappa (rear axle). The path is re-sent every second like the planner; a
// scan every 0.1 s with `obstacles` (base frame).
AckRun loopAck(RppController& c, Pose2D pose, const DirPath& path, const std::string& id, double seconds,
               const std::vector<std::array<double, 2>>& obstacles = {}) {
  AckRun r; double v = 0; const double kmax = 1.0 / 1.9, dt = 0.05;
  for (int k = 0; k * dt <= seconds + 1e-9; ++k) {
    const double t = k * dt;
    if (k % 20 == 0) c.setPath(t, id, path.poses, false, "", path.dirs);
    if (k % 2 == 0) c.onScan(t, scanOf(obstacles));
    const auto o = c.update(t, pose, v);
    r.steps.push_back({t, o.v, o.w, o.why});
    for (const auto& e : o.events) r.events.push_back(e);
    v = o.v;
    const double kappa = std::fabs(o.v) > 1e-12 ? std::clamp(o.w / o.v, -kmax, kmax) : 0.0;
    pose.x += o.v * dt * std::cos(pose.yaw); pose.y += o.v * dt * std::sin(pose.yaw);
    pose.yaw = wrap(pose.yaw + o.v * kappa * dt);
    if (!r.events.empty() && r.events.back().state != "ACTIVE") break;
  }
  r.pose = pose;
  return r;
}
bool hasEvent(const AckRun& r, const std::string& state) {
  for (const auto& e : r.events) if (e.state == state) return true;
  return false;
}
void expectNoTurnInPlace(const AckRun& r) {
  for (const auto& s : r.steps) EXPECT_FALSE(s.v == 0.0 && s.w != 0.0) << "t " << s.t << " w " << s.w << " " << s.why;
}
}  // namespace

TEST(Ackermann, FollowsReverseSegment) {  // path (0,0)->(-1,0) all reverse, robot at the origin facing +x
  RppController c(ackermann());
  c.setGoal(0.0, "g1", -1.0, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{-1, 0, -1}}), "g1", 30);
  ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));
  ASSERT_GE(r.steps.size(), 2u);
  for (size_t i = 0; i + 1 < r.steps.size(); ++i) EXPECT_LT(r.steps[i].v, 0.0) << "t " << r.steps[i].t;  // all the way
  EXPECT_LE(std::hypot(r.pose.x + 1.0, r.pose.y), 0.1);
}

TEST(Ackermann, StopsAtCuspThenReverses) {  // forward to (1,0), then back to (0.5,0)
  RppController c(ackermann());
  c.setGoal(0.0, "g1", 0.5, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{1, 0, 1}, {0.5, 0, -1}}), "g1", 40);
  size_t rev = 0;
  while (rev < r.steps.size() && r.steps[rev].v >= 0.0) ++rev;
  ASSERT_LT(rev, r.steps.size()) << "never reversed";
  size_t stop = rev;
  while (stop > 0 && r.steps[stop - 1].v == 0.0) --stop;
  ASSERT_GT(stop, 0u);
  EXPECT_GT(r.steps[stop - 1].v, 0.0);                    // it was driving forward, then v reached 0 ...
  for (size_t i = stop; i < rev; ++i) EXPECT_EQ(r.steps[i].w, 0.0);
  EXPECT_GE(r.steps[rev].t - r.steps[stop].t, 0.5);       // ... and stayed 0 for cusp_dwell_s before the first v < 0
  EXPECT_TRUE(hasEvent(r, "SUCCEEDED"));
  EXPECT_LE(std::hypot(r.pose.x - 0.5, r.pose.y), 0.05);
}

TEST(Ackermann, OvershotCuspDoesNotDriveOn) {  // Review Focus 3: 0.2 m past the forward segment's end, the cusp behind
  RppController c(ackermann());
  c.setGoal(0.0, "g1", 0.5, 0.0, 0.0);
  const auto r = loopAck(c, {1.2, 0, 0}, legs(0, 0, {{1, 0, 1}, {0.5, 0, -1}}), "g1", 40);
  ASSERT_FALSE(r.steps.empty());
  for (const auto& s : r.steps) EXPECT_LE(s.v, 0.0) << "t " << s.t << " " << s.why;
  EXPECT_TRUE(hasEvent(r, "SUCCEEDED"));                  // it reverses to the goal instead
}

TEST(Ackermann, CurvatureClamped) {  // a radius 0.8 m arc is tighter than R_min 1.9 m: |w| <= |v| / 1.9 on every output
  RppController c(ackermann());
  Path arc;
  for (int i = 0; i <= 60; ++i) { const double a = i * deg(3); arc.push_back({0.8 * std::sin(a), 0.8 - 0.8 * std::cos(a)}); }
  c.setGoal(0.0, "g1", arc.back()[0], arc.back()[1], std::nullopt);
  const auto r = loopAck(c, {0, 0, 0}, {arc, {}}, "g1", 20);
  bool at_limit = false;
  for (const auto& s : r.steps) {
    EXPECT_LE(std::fabs(s.w), std::fabs(s.v) / 1.9 + 1e-6) << "t " << s.t;
    at_limit |= s.v > 0.0 && std::fabs(s.w) >= s.v / 1.9 - 1e-9;
  }
  EXPECT_TRUE(at_limit);                                  // the limit was reached, not just never approached
}

TEST(Ackermann, NeverTurnsInPlace) {  // goal 90 deg off the heading: no output with v == 0 and w != 0
  {  // the path leaves 90 deg to the left (the differential mode rotates to it in place)
    RppController c(ackermann());
    c.setGoal(0.0, "g1", 0.0, 2.0, deg(90));
    const auto r = loopAck(c, {0, 0, 0}, {line(0, 0, 0, 2), {}}, "g1", 30);
    ASSERT_FALSE(r.steps.empty());
    EXPECT_GT(r.steps[0].v, 0.0);                         // drives an arc instead
    expectNoTurnInPlace(r);
  }
  {  // the goal heading is 90 deg off the arrival heading (the differential mode turns in place at the goal)
    RppController c(ackermann());
    c.setGoal(0.0, "g1", 1.5, 0.0, deg(90));
    const auto r = loopAck(c, {0, 0, 0}, {line(0, 0, 1.5, 0), {}}, "g1", 30);
    EXPECT_TRUE(hasEvent(r, "ABORTED"));
    expectNoTurnInPlace(r);
  }
}

TEST(Ackermann, ReverseObstacleBehindStops) {  // Review Focus 4: reversing, a scan point 0.17 m behind the outline --
  // outside it and outside the stop zone (0.10 m round it), inside the reverse sweep: collision_ahead. The plan said
  // 0.3 m behind the footprint, but at max_reverse_vel 0.2 m/s the max_allowed_time_to_collision 1.0 s sweep reaches
  // only 0.2 m behind the outline, so that point (kept below) cannot stop it. The point inside the sweep does not stop
  // forward driving either: the sweep follows the sign of v.
  const auto params = ackermann();
  double rear = 0, zone_rear = 0;  // the outline's and the stop zone's rear edges (base frame): -0.31, -0.41
  for (const auto& q : params.footprint) rear = std::min(rear, q[0]);
  for (const auto& q : params.stop_zone) zone_rear = std::min(zone_rear, q[0]);
  const double sweep = params.max_reverse_vel * params.max_allowed_time_to_collision;  // 0.2 m
  struct Case { double behind; int dir; bool stops; };
  for (const Case k : {Case{0.17, -1, true}, Case{0.30, -1, false}, Case{0.17, 1, false}}) {
    const double x = rear - k.behind;
    ASSERT_LT(x, zone_rear);                                // outside the stop zone
    if (k.behind < 0.2) ASSERT_LT(k.behind, sweep); else ASSERT_GT(k.behind, sweep);  // inside / beyond the sweep
    RppController c(params);
    c.setGoal(0.0, "g1", 2.0 * k.dir, 0.0, 0.0);
    const auto p = legs(0, 0, {{2.0 * k.dir, 0, static_cast<double>(k.dir)}});
    c.setPath(0.0, "g1", p.poses, false, "", p.dirs); c.onScan(0.0, scanOf({}));
    ASSERT_GT(c.update(0.0, {0, 0, 0}, 0.0).v * k.dir, 0.0);  // driving in dir
    c.onScan(0.05, scanOf({{x, 0.01}}));
    const auto o = c.update(0.05, {0.01 * k.dir, 0, 0}, 0.2 * k.dir);
    if (k.stops) { EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0); EXPECT_EQ(o.why, "collision_ahead"); }
    else { EXPECT_GT(o.v * k.dir, 0.0) << k.behind << " m, dir " << k.dir; EXPECT_EQ(o.why, "follow"); }
  }
}

TEST(Ackermann, ObstacleAheadWhileReversing) {  // Review Focus 4: a point 0.5 m ahead, outside the stop zone: keeps v < 0
  RppController c(ackermann());
  c.setGoal(0.0, "g1", -2.0, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{-2, 0, -1}}), "g1", 3, {{0.5, 0.01}});
  ASSERT_FALSE(r.steps.empty());
  for (const auto& s : r.steps) EXPECT_LT(s.v, 0.0) << "t " << s.t << " " << s.why;
}

TEST(Ackermann, FinalHeadingNotRotated) {  // xy reached with a yaw error of 0.3 > 0.1396: ABORTED, no turn in place
  RppController c(ackermann());
  c.setGoal(0.0, "g1", 1.0, 0.0, 0.3);
  const auto r = loopAck(c, {0, 0, 0}, {line(0, 0, 1, 0), {}}, "g1", 30);
  ASSERT_FALSE(r.events.empty());
  EXPECT_EQ(r.events.back().state, "ABORTED"); EXPECT_EQ(r.events.back().reason, "final_heading");
  EXPECT_TRUE(c.xyReached());
  EXPECT_LE(std::hypot(r.pose.x - 1.0, r.pose.y), 0.05);
  expectNoTurnInPlace(r);
}

TEST(Ackermann, ErrorPathAborts) {  // Review Focus 1: the planner's error path (search limit) ends the goal
  RppController c(ackermann());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  c.setPath(0.1, "g1", {}, true, "search_limit"); c.onScan(0.1, scanOf({}));
  const auto o = c.update(0.1, {0, 0, 0}, 0.0);
  EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0);
  ASSERT_FALSE(o.events.empty());
  EXPECT_EQ(o.events.back().state, "ABORTED"); EXPECT_EQ(o.events.back().reason, "search_limit");
  EXPECT_EQ(o.events.back().id, "g1");
}

TEST(Ackermann, ReverseCappedAtMaxReverse) {  // a reverse segment with desired_linear_vel 0.3: every v >= -0.2
  RppController c(ackermann());
  c.setGoal(0.0, "g1", -2.0, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{-2, 0, -1}}), "g1", 30);
  double min_v = 0;
  for (const auto& s : r.steps) { EXPECT_GE(s.v, -0.2) << "t " << s.t; min_v = std::min(min_v, s.v); }
  EXPECT_DOUBLE_EQ(min_v, -0.2);                          // the cap is what limits it
  EXPECT_TRUE(hasEvent(r, "SUCCEEDED"));
}

// controller rulings (Task 5)
TEST(Ackermann, GoalCheckArmsOnLastSegmentOnly) {  // ruling 1: a U-turn path ends where the robot starts
  const auto path = legs(0, 0, {{1.0, 0, 1}, {-0.5, 0, -1}, {0.0, 0, 1}});  // forward, back past the start, forward to it
  {  // same place, opposite heading: no end at t = 0 (latched xy with a yaw error of pi would abort "final_heading")
    RppController c(ackermann());
    c.setGoal(0.0, "g1", 0.0, 0.0, M_PI);
    c.setPath(0.0, "g1", path.poses, false, "", path.dirs); c.onScan(0.0, scanOf({}));
    const auto o = c.update(0.0, {0, 0, 0}, 0.0);
    for (const auto& e : o.events) EXPECT_EQ(e.state, "ACTIVE");
    EXPECT_FALSE(c.xyReached());
    EXPECT_GT(o.v, 0.0); EXPECT_EQ(o.why, "follow");      // drives the first (forward) segment
  }
  {  // the reverse leg passes the end point mid-path: the goal ends only after the last segment is driven
    RppController c(ackermann());
    c.setGoal(0.0, "g1", 0.0, 0.0, 0.0);
    const auto r = loopAck(c, {0, 0, 0}, path, "g1", 60);
    ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));
    size_t last_rev = 0;
    for (size_t i = 0; i < r.steps.size(); ++i) if (r.steps[i].v < 0.0) last_rev = i;
    ASSERT_GT(last_rev, 0u);
    EXPECT_LT(r.steps[last_rev].t + 0.5, r.steps.back().t);   // dwell, then forward to the end
    EXPECT_LE(std::hypot(r.pose.x, r.pose.y), 0.05);
  }
}

namespace {
// A teardrop loop, one forward segment without a cusp: right turn 60 deg, left turn 300 deg, right turn 60 deg, all of
// radius R (centres (0, -R), (sqrt(3) R, 0), (0, R)). It starts at the origin facing +x and ends there facing -x;
// near the origin its first and last poses run side by side, about s^2 / (2 R) apart.
Path teardrop(double R) {
  Path p{{0.0, 0.0}};
  auto arc = [&](double cx, double cy, double from, double to, double side) {  // side +1 left turn, -1 right turn
    const int n = static_cast<int>(std::ceil(R * std::fabs(to - from) / 0.1));
    for (int i = 1; i <= n; ++i) {
      const double h = from + (to - from) * i / n;  // heading
      p.push_back({cx + side * R * std::sin(h), cy - side * R * std::cos(h)});
    }
  };
  arc(0.0, -R, 0.0, -M_PI / 3, -1);
  arc(std::sqrt(3.0) * R, 0.0, -M_PI / 3, 4 * M_PI / 3, 1);
  arc(0.0, R, 4 * M_PI / 3, M_PI, -1);
  return p;
}
}  // namespace

TEST(Ackermann, LoopEndingAtStartIsDrivenFirst) {  // fix round 1: a U-turn without a cusp (one forward segment, a
  // teardrop loop) ends where the robot starts, facing back -- the goal is decided at the end of the loop, not at t = 0
  const double R = 2.5;
  const DirPath loop{teardrop(R), std::vector<int>(teardrop(R).size(), 1)};
  ASSERT_LE(std::hypot(loop.poses.back()[0], loop.poses.back()[1]), 1e-9);
  {
    RppController c(ackermann());
    c.setGoal(0.0, "g1", 0.0, 0.0, M_PI);
    const auto r = loopAck(c, {0, 0, 0}, loop, "g1", 150);
    ASSERT_FALSE(r.steps.empty());
    EXPECT_GT(r.steps[0].v, 0.0); EXPECT_EQ(r.steps[0].why, "follow");  // drives the loop's first turn
    ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));
    EXPECT_GT(r.steps.back().t, 0.9 * (7 * M_PI / 3 * R) / 0.3);         // after the loop: 18.3 m at <= 0.3 m/s
    EXPECT_LE(std::hypot(r.pose.x, r.pose.y), 0.05);
  }
  {  // the robot on the loop's last poses, 0.1 m from the origin, facing +x: its nearest pose stays at the loop's start
     // (0.004 m away) instead of jumping to the end (0 m away), so it drives the loop at full speed, not the last 0.1 m
    RppController c(ackermann());
    c.setGoal(0.0, "g1", 0.0, 0.0, M_PI);
    const auto& q = loop.poses[loop.poses.size() - 2];
    const auto r = loopAck(c, {q[0], q[1], 0}, loop, "g1", 5);
    ASSERT_FALSE(r.steps.empty());
    EXPECT_NEAR(r.steps[0].v, 0.3, 1e-9);                               // 18 m to go, not 0.1 m
    for (const auto& s : r.steps) { EXPECT_GT(s.v, 0.0) << "t " << s.t << " " << s.why; EXPECT_EQ(s.why, "follow"); }
    EXPECT_TRUE(r.events.empty() || r.events.back().state == "ACTIVE");
    EXPECT_GT(std::hypot(r.pose.x, r.pose.y), 1.2);                     // ~1.5 m along the first turn in 5 s
    EXPECT_LT(r.pose.y, -0.3);
  }
}

TEST(Ackermann, ShortSegmentAfterCuspIsSkipped) {  // ruling 2: a 0.02 m leg (< cusp_tolerance 0.03) between two forward
  // legs; after the dwell at the first cusp the robot already is within cusp_tolerance of that leg's end
  ASSERT_LT(0.02, ackermann().cusp_tolerance);
  RppController c(ackermann());
  c.setGoal(0.0, "g1", 1.8, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{1.0, 0, 1}, {0.98, 0, -1}, {1.8, 0, 1}}), "g1", 40);
  ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));                  // no stall
  int stops = 0;
  for (size_t i = 0; i < r.steps.size(); ++i) {
    EXPECT_GE(r.steps[i].v, 0.0) << "t " << r.steps[i].t;  // the short reverse leg is not driven: no back and forth
    if (i > 0 && r.steps[i - 1].v > 0.0 && r.steps[i].v == 0.0) ++stops;
  }
  EXPECT_EQ(stops, 2);                                    // the dwell at the cusp and the stop at the goal
  EXPECT_LE(std::hypot(r.pose.x - 1.8, r.pose.y), 0.05);
}

TEST(Ackermann, ShortLastSegmentLeftToGoalChecker) {  // ruling 2: a short last leg after a cusp is ended by the goal
  // checker: +0.077 m (like Turn90's) and +0.02 m (< cusp_tolerance 0.03)
  for (const double end : {0.377, 0.32}) {
    RppController c(ackermann());
    c.setGoal(0.0, "g1", end, 0.0, 0.0);
    const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{1.0, 0, 1}, {0.3, 0, -1}, {end, 0, 1}}), "g1", 40);
    ASSERT_TRUE(hasEvent(r, "SUCCEEDED")) << end;
    double min_v = 0;
    for (const auto& s : r.steps) min_v = std::min(min_v, s.v);
    EXPECT_LT(min_v, 0.0) << end;                         // it drove the reverse leg (passing the end point on the way)
    EXPECT_LE(std::hypot(r.pose.x - end, r.pose.y), 0.05) << end;
  }
}

TEST(Ackermann, SlowsIntoCusp) {  // ruling 3: the approach slowdown counts the distance to the cusp, not to the path end
  auto step = [](const DirPath& p) {
    RppController c(ackermann());
    c.setGoal(0.0, "g1", p.poses.back()[0], p.poses.back()[1], std::nullopt);
    c.setPath(0.0, "g1", p.poses, false, "", p.dirs); c.onScan(0.0, scanOf({}));
    return c.update(0.0, {1.6, 0, 0}, 0.3);
  };
  EXPECT_NEAR(step(legs(0, 0, {{3.0, 0, 1}})).v, 0.3, 1e-9);                  // 1.4 m to go: full speed
  EXPECT_NEAR(step(legs(0, 0, {{2.0, 0, 1}, {1.0, 0, -1}})).v, 0.2, 1e-9);   // 0.4 m to the cusp: 0.3 * 0.4 / 0.6
  RppController c(ackermann());                            // closed loop: arrives at the cusp slowly
  c.setGoal(0.0, "g1", 1.0, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{2.0, 0, 1}, {1.0, 0, -1}}), "g1", 40);
  size_t i = 0;
  while (i + 1 < r.steps.size() && !(r.steps[i].v > 0.0 && r.steps[i + 1].v == 0.0)) ++i;
  ASSERT_LT(i + 1, r.steps.size());
  EXPECT_LE(r.steps[i].v, 0.1 + 1e-9);                    // the last forward command: min_approach_linear_velocity
  EXPECT_TRUE(hasEvent(r, "SUCCEEDED"));
}

TEST(Ackermann, PathWithoutDirIsForward) {  // ruling 4: a path without dir (the grid A* planner's) is driven forward
  RppController c(ackermann());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, {line(0, 0, 2, 0), {}}, "g1", 30);
  ASSERT_TRUE(hasEvent(r, "SUCCEEDED"));
  for (const auto& s : r.steps) EXPECT_GE(s.v, 0.0);
  EXPECT_LE(std::hypot(r.pose.x - 2.0, r.pose.y), 0.05);
}

TEST(Ackermann, StopZoneStopsBothWays) {  // design 3: the ring round the body stops forward and reverse driving alike
  for (const int dir : {1, -1}) {
    RppController c(ackermann());
    c.setGoal(0.0, "g1", 2.0 * dir, 0.0, 0.0);
    const auto p = legs(0, 0, {{2.0 * dir, 0, static_cast<double>(dir)}});
    c.setPath(0.0, "g1", p.poses, false, "", p.dirs); c.onScan(0.0, scanOf({}));
    EXPECT_GT(c.update(0.0, {0, 0, 0}, 0.0).v * dir, 0.0) << "dir " << dir;
    c.onScan(0.05, scanOf({{-0.35, 0.25}, {-0.35, -0.25}, {0.15, 0.25}, {0.15, -0.25}}));  // 4 > max_points 3
    const auto o = c.update(0.05, {0, 0, 0}, 0.0);
    EXPECT_EQ(o.v, 0.0); EXPECT_EQ(o.w, 0.0); EXPECT_EQ(o.why, "collision_stop") << "dir " << dir;
  }
}

TEST(Ackermann, NewPathNeverFlipsDirectionWithoutDwell) {  // the planner replans from the moving robot: a new path that
  // starts in the other direction is a cusp at the robot -- (0, 0) for cusp_dwell_s first
  RppController c(ackermann());
  c.setGoal(0.0, "g1", -1.0, 0.0, 0.0);
  const auto fwd = legs(0, 0, {{2, 0, 1}});
  c.setPath(0.0, "g1", fwd.poses, false, "", fwd.dirs); c.onScan(0.0, scanOf({}));
  ASSERT_GT(c.update(0.0, {0, 0, 0}, 0.0).v, 0.0);
  const auto back = legs(0.05, 0, {{-1, 0, -1}});
  c.setPath(0.05, "g1", back.poses, false, "", back.dirs);
  double first_rev = -1;
  for (int k = 1; k <= 30 && first_rev < 0; ++k) {
    const double t = k * 0.05;
    if (k % 2 == 0) c.onScan(t, scanOf({}));
    const auto o = c.update(t, {0.05, 0, 0}, 0.0);
    if (o.v < 0.0) first_rev = t;
    else { EXPECT_EQ(o.v, 0.0) << "t " << t; EXPECT_EQ(o.w, 0.0); }
  }
  ASSERT_GT(first_rev, 0.0);
  EXPECT_GE(first_rev - 0.05, 0.5);
}

TEST(ControllerParams, AckermannKeysDefaultOffAndLoad) {
  const auto t = tracer();  // the Tracer's file has none of them: the previous behaviour
  EXPECT_FALSE(t.allow_reversing); EXPECT_DOUBLE_EQ(t.max_reverse_vel, 0.0); EXPECT_DOUBLE_EQ(t.max_curvature, 0.0);
  EXPECT_DOUBLE_EQ(t.cusp_dwell_s, 0.5); EXPECT_DOUBLE_EQ(t.cusp_tolerance, 0.03); EXPECT_TRUE(t.final_heading_in_place);
  nlohmann::json j;  // an Ackermann robot's rendered file: the golden plus the derived keys
  {
    std::ifstream f(std::string(PURE_PURSUIT_DIR) + "/../../../../tests/golden/tracer_mini/pure_pursuit_tracer.json");
    f >> j;
  }
  j["allow_reversing"] = true; j["max_reverse_vel"] = 0.2; j["max_curvature"] = 1.0 / 1.9;
  j["use_rotate_to_heading"] = false; j["final_heading_in_place"] = false; j["cusp_dwell_s"] = 0.8; j["cusp_tolerance"] = 0.05;
  const std::string path = ::testing::TempDir() + "pure_pursuit_ackermann_test.json";
  { std::ofstream f(path); f << j.dump(); }
  ControllerParams p; std::string err;
  const bool ok = loadControllerParams(path, p, err);
  std::remove(path.c_str());
  ASSERT_TRUE(ok) << err;
  EXPECT_TRUE(p.allow_reversing); EXPECT_DOUBLE_EQ(p.max_reverse_vel, 0.2); EXPECT_DOUBLE_EQ(p.max_curvature, 1.0 / 1.9);
  EXPECT_FALSE(p.use_rotate_to_heading); EXPECT_FALSE(p.final_heading_in_place);
  EXPECT_DOUBLE_EQ(p.cusp_dwell_s, 0.8); EXPECT_DOUBLE_EQ(p.cusp_tolerance, 0.05);
}

// --- Ackermann U-turn keys (docs/superpowers/plans/2026-11-29-uturn.md): cusp latch, measured standstill, heading
// progress, replan at each cusp, bounded final-heading replans ---
namespace {
ControllerParams uturn() {
  auto p = ackermann();
  p.cusp_latch = true; p.cusp_standstill_vel = 0.02; p.progress_heading_rad = 0.17;
  p.replan_at_cusp = true; p.final_heading_replans = 2;
  return p;
}
// one update with a fresh empty scan
RppController::Output step(RppController& c, double t, const Pose2D& pose, double v) {
  c.onScan(t, scanOf({}));
  return c.update(t, pose, v);
}
// forward to (1, 0), then back to (0.5, 0); the robot stands at the cusp
const DirPath kFwdBack = legs(0, 0, {{1, 0, 1}, {0.5, 0, -1}});
}  // namespace

TEST(AckermannUturn, DefaultsOffAndLoad) {
  const auto t = tracer();
  EXPECT_FALSE(t.cusp_latch); EXPECT_DOUBLE_EQ(t.cusp_standstill_vel, 0.0); EXPECT_DOUBLE_EQ(t.progress_heading_rad, 0.0);
  EXPECT_FALSE(t.replan_at_cusp); EXPECT_EQ(t.final_heading_replans, 0);
  EXPECT_DOUBLE_EQ(t.replan_timeout_s, 3.0); EXPECT_DOUBLE_EQ(t.standstill_timeout_s, 2.0);
  EXPECT_DOUBLE_EQ(t.replan_min_move_m, 0.05);
  nlohmann::json j = {{"use_collision_detection", false}, {"cusp_latch", true}, {"cusp_standstill_vel", 0.03},
                      {"progress_heading_rad", 0.17}, {"replan_at_cusp", true}, {"replan_timeout_s", 2.0},
                      {"final_heading_replans", 3}, {"standstill_timeout_s", 1.5}, {"replan_min_move_m", 0.1}};
  const std::string path = ::testing::TempDir() + "pure_pursuit_uturn_test.json";
  { std::ofstream f(path); f << j.dump(); }
  ControllerParams p; std::string err;
  ASSERT_TRUE(loadControllerParams(path, p, err)) << err;
  EXPECT_TRUE(p.cusp_latch); EXPECT_DOUBLE_EQ(p.cusp_standstill_vel, 0.03); EXPECT_DOUBLE_EQ(p.progress_heading_rad, 0.17);
  EXPECT_TRUE(p.replan_at_cusp); EXPECT_DOUBLE_EQ(p.replan_timeout_s, 2.0); EXPECT_EQ(p.final_heading_replans, 3);
  EXPECT_DOUBLE_EQ(p.standstill_timeout_s, 1.5); EXPECT_DOUBLE_EQ(p.replan_min_move_m, 0.1);
  j["replan_timeout_s"] = 0.0;
  { std::ofstream f(path); f << j.dump(); }
  EXPECT_FALSE(loadControllerParams(path, p, err));
  EXPECT_NE(err.find("replan_timeout_s"), std::string::npos) << err;
  std::remove(path.c_str());
}

TEST(AckermannUturn, CuspLatchHoldsAgainstPoseNoise) {  // at the cusp, then the pose jumps 0.06 m back (noise)
  for (const bool latch : {false, true}) {
    auto p = ackermann(); p.cusp_latch = latch;
    RppController c(p);
    c.setGoal(0.0, "g", 0.5, 0.0, 0.0);
    c.setPath(0.0, "g", kFwdBack.poses, false, "", kFwdBack.dirs);
    EXPECT_GT(step(c, 0.0, {0.8, 0, 0}, 0.1).v, 0.0);
    EXPECT_EQ(step(c, 0.05, {1.0, 0, 0}, 0.0).why, "cusp_stop");
    const auto o = step(c, 0.10, {0.94, 0, 0}, 0.0);   // off the cusp by more than cusp_tolerance
    if (latch) { EXPECT_EQ(o.why, "cusp_stop"); EXPECT_EQ(o.v, 0.0); }
    else EXPECT_EQ(o.why, "follow");                    // the old behaviour: back into following forward
  }
}

TEST(AckermannUturn, DwellCountsFromMeasuredStandstill) {
  auto p = ackermann(); p.cusp_latch = true; p.cusp_standstill_vel = 0.02;
  RppController c(p);
  c.setGoal(0.0, "g", 0.5, 0.0, 0.0);
  c.setPath(0.0, "g", kFwdBack.poses, false, "", kFwdBack.dirs);
  // (0, 0) from t = 0 but the robot still rolls (v_meas 0.1) until t = 1.0
  double first_rev = -1;
  for (int k = 0; k <= 60 && first_rev < 0; ++k) {
    const double t = k * 0.05;
    const auto o = step(c, t, {1.0, 0, 0}, t < 1.0 ? 0.1 : 0.0);
    if (o.v < 0) first_rev = t;
  }
  ASSERT_GT(first_rev, 0.0);
  EXPECT_GE(first_rev, 1.0 + 0.5 - 1e-9);  // cusp_dwell_s from the standstill, not from the first zero command
  EXPECT_LE(first_rev, 1.0 + 0.5 + 0.11);
}

TEST(AckermannUturn, NoisyTwistStillEndsDwell) {  // the twist never reads still: dwelt after cusp_dwell_s + 2 s
  auto p = ackermann(); p.cusp_latch = true; p.cusp_standstill_vel = 0.02;
  RppController c(p);
  c.setGoal(0.0, "g", 0.5, 0.0, 0.0);
  c.setPath(0.0, "g", kFwdBack.poses, false, "", kFwdBack.dirs);
  double first_rev = -1;
  for (int k = 0; k <= 80 && first_rev < 0; ++k) {
    const double t = k * 0.05;
    if (step(c, t, {1.0, 0, 0}, 0.03).v < 0) first_rev = t;
  }
  ASSERT_GT(first_rev, 0.0);
  EXPECT_NEAR(first_rev, 2.5, 0.06);
}

TEST(AckermannUturn, HeadingTowardGoalCountsAsProgress) {  // xy within 0.3 m for 20 s, the heading error shrinking
  for (const double ph : {0.0, 0.17}) {
    auto p = ackermann(); p.progress_heading_rad = ph;
    RppController c(p);
    c.setGoal(0.0, "g", 3.0, 0.0, 0.0);
    const auto path = legs(0, 0, {{3, 0, 1}});
    bool aborted = false;
    for (int k = 0; k <= 400 && !aborted; ++k) {  // 20 s, the yaw going from 3.0 rad toward 0 at 0.15 rad/s
      const double t = k * 0.05;
      if (k % 20 == 0) c.setPath(t, "g", path.poses, false, "", path.dirs);
      for (const auto& e : step(c, t, {0.05 * std::sin(t), 0, 3.0 - 0.15 * t}, 0.0).events)
        aborted |= e.state == "ABORTED" && e.reason == "no_progress";
    }
    EXPECT_EQ(aborted, ph == 0.0) << "progress_heading_rad " << ph;
  }
}

TEST(AckermannUturn, HeadingAwayFromGoalIsNoProgress) {  // turning back and forth without nearing the goal heading
  RppController c(uturn());
  c.setGoal(0.0, "g", 3.0, 0.0, 0.0);
  const auto path = legs(0, 0, {{3, 0, 1}});
  bool aborted = false;  // the first swing down resets the anchor twice; then it never gains 0.17 on it again
  for (int k = 0; k <= 600 && !aborted; ++k) {
    const double t = k * 0.05;
    if (k % 20 == 0) c.setPath(t, "g", path.poses, false, "", path.dirs);
    for (const auto& e : step(c, t, {0, 0, 1.5 + 0.5 * std::sin(t)}, 0.0).events)
      aborted |= e.state == "ABORTED" && e.reason == "no_progress";
  }
  EXPECT_TRUE(aborted);
}

TEST(AckermannUturn, ReplanAtCuspWaitsForAnswerAndDrivesIt) {
  RppController c(uturn());
  c.setGoal(0.0, "g", 0.5, 0.0, 0.0);
  c.setPath(0.0, "g", kFwdBack.poses, false, "", kFwdBack.dirs);
  std::optional<ReplanRequest> req;
  double t = 0;
  for (int k = 0; k <= 40 && !req; ++k) {
    t = k * 0.05;
    const auto o = step(c, t, {1.0, 0, 0}, 0.0);
    EXPECT_EQ(o.v, 0.0);
    if (o.replan) { req = o.replan; EXPECT_EQ(o.why, "replan_wait"); }
    else EXPECT_EQ(o.why, "cusp_stop");
  }
  ASSERT_TRUE(req);
  EXPECT_EQ(req->goal_id, "g"); EXPECT_EQ(req->reason, "cusp"); EXPECT_EQ(req->seq, 1);
  EXPECT_NEAR(t, 0.5, 0.06);  // once dwelt
  // waiting: the old path re-sent and a stale answer change nothing
  c.setPath(t + 0.05, "g", kFwdBack.poses, false, "", kFwdBack.dirs);
  c.setPath(t + 0.05, "g", legs(1.0, 0, {{3, 0, 1}}).poses, false, "", {}, 0);
  auto o = step(c, t + 0.1, {1.0, 0, 0}, 0.0);
  EXPECT_EQ(o.why, "replan_wait"); EXPECT_FALSE(o.replan);
  // the answer: from the robot back to (0.5, 0.05)
  const auto ans = legs(1.0, 0.0, {{0.5, 0.05, -1}});
  c.setPath(t + 0.15, "g", ans.poses, false, "", ans.dirs, req->seq);
  o = step(c, t + 0.2, {1.0, 0, 0}, 0.0);
  EXPECT_LT(o.v, 0.0);
  EXPECT_EQ(o.why, "follow");
  // the answered path re-sent: the place on it kept; no second request right here
  c.setPath(t + 0.25, "g", ans.poses, false, "", ans.dirs);
  EXPECT_FALSE(step(c, t + 0.3, {0.98, 0.0, 0}, -0.1).replan);
}

TEST(AckermannUturn, ReplanErrorOrSilenceDrivesTheOldPath) {
  for (const bool silent : {false, true}) {
    RppController c(uturn());
    c.setGoal(0.0, "g", 0.5, 0.0, 0.0);
    c.setPath(0.0, "g", kFwdBack.poses, false, "", kFwdBack.dirs);
    std::optional<ReplanRequest> req; double t = 0;
    for (int k = 0; k <= 40 && !req; ++k) { t = k * 0.05; req = step(c, t, {1.0, 0, 0}, 0.0).replan; }
    ASSERT_TRUE(req);
    if (!silent) c.setPath(t + 0.05, "g", {}, true, "start_in_lethal", {}, req->seq);
    double first_rev = -1;
    for (int k = 1; k <= 100 && first_rev < 0; ++k) {
      const double tk = t + k * 0.05;
      if (k % 20 == 0) c.setPath(tk, "g", kFwdBack.poses, false, "", kFwdBack.dirs);
      const auto o = step(c, tk, {1.0, 0, 0}, 0.0);
      EXPECT_TRUE(o.events.empty() || o.events.back().state == "ACTIVE");
      EXPECT_FALSE(o.replan);
      if (o.v < 0) first_rev = tk - t;
    }
    ASSERT_GT(first_rev, 0.0) << (silent ? "silent" : "error");
    if (silent) EXPECT_NEAR(first_rev, 3.0, 0.11);   // replan_timeout_s
    else EXPECT_LE(first_rev, 0.11);
    EXPECT_TRUE(c.active());
  }
}

TEST(AckermannUturn, ReplannedUturnClosedLoop) {  // fwd-back path; every cusp answered with a fresh path from the pose
  RppController c(uturn());
  c.setGoal(0.0, "g", 0.5, 0.0, 0.0);
  DirPath path = kFwdBack;
  Pose2D pose{0, 0, 0}; double v = 0; int answers = 0; bool done = false;
  for (int k = 0; k <= 800 && !done; ++k) {
    const double t = k * 0.05;
    if (k % 20 == 0) c.setPath(t, "g", path.poses, false, "", path.dirs);
    const auto o = step(c, t, pose, v);
    if (o.replan) {  // the planner: straight back to the goal from where the robot stands
      path = legs(pose.x, pose.y, {{0.5, 0.0, -1}});
      c.setPath(t, "g", path.poses, false, "", path.dirs, o.replan->seq);
      ++answers;
    }
    for (const auto& e : o.events) done |= e.state == "SUCCEEDED";
    v = o.v;
    pose.x += o.v * 0.05 * std::cos(pose.yaw); pose.y += o.v * 0.05 * std::sin(pose.yaw);
  }
  EXPECT_TRUE(done);
  EXPECT_EQ(answers, 1);
  EXPECT_LE(std::hypot(pose.x - 0.5, pose.y), 0.1);
}

TEST(AckermannUturn, FinalHeadingReplansThenAborts) {  // xy reached with the yaw 0.3 off: stop, ask twice, then ABORTED
  RppController c(uturn());
  c.setGoal(0.0, "g", 1.0, 0.0, 0.3);
  const auto path = legs(0, 0, {{1, 0, 1}});
  c.setPath(0.0, "g", path.poses, false, "", path.dirs);
  int requests = 0; std::string end;
  double t = 0;
  for (int k = 0; k <= 400 && end.empty(); ++k) {
    t = k * 0.05;
    const auto o = step(c, t, {1.0, 0, 0}, 0.0);
    EXPECT_EQ(o.v, 0.0);
    if (o.replan) {
      ++requests;
      EXPECT_EQ(o.replan->reason, "final_heading");
      EXPECT_FALSE(c.xyReached());
      c.setPath(t, "g", path.poses, false, "", path.dirs, o.replan->seq);  // the same path again (no better one)
    }
    for (const auto& e : o.events) if (e.state != "ACTIVE") end = e.state + ":" + e.reason;
  }
  EXPECT_EQ(requests, 2);
  EXPECT_EQ(end, "ABORTED:final_heading");
}

TEST(AckermannUturn, FinalHeadingReplanErrorAborts) {
  RppController c(uturn());
  c.setGoal(0.0, "g", 1.0, 0.0, 0.3);
  const auto path = legs(0, 0, {{1, 0, 1}});
  c.setPath(0.0, "g", path.poses, false, "", path.dirs);
  std::optional<ReplanRequest> req; double t = 0;
  for (int k = 0; k <= 40 && !req; ++k) { t = k * 0.05; req = step(c, t, {1.0, 0, 0}, 0.0).replan; }
  ASSERT_TRUE(req);
  EXPECT_NEAR(t, 0.5, 0.06);  // stopped for cusp_dwell_s first
  c.setPath(t, "g", {}, true, "no_path", {}, req->seq);
  const auto o = step(c, t + 0.05, {1.0, 0, 0}, 0.0);
  ASSERT_FALSE(o.events.empty());
  EXPECT_EQ(o.events.back().state, "ABORTED"); EXPECT_EQ(o.events.back().reason, "final_heading");
}

TEST(AckermannUturn, FinalHeadingReplanAnswerReachesGoal) {  // the answer brings the robot to the goal's heading
  RppController c(uturn());
  c.setGoal(0.0, "g", 1.0, 0.0, 0.0);
  const auto path = legs(0, 0, {{1, 0, 1}});
  c.setPath(0.0, "g", path.poses, false, "", path.dirs);
  std::optional<ReplanRequest> req; double t = 0;
  for (int k = 0; k <= 40 && !req; ++k) { t = k * 0.05; req = step(c, t, {1.0, 0, 0.3}, 0.0).replan; }
  ASSERT_TRUE(req);
  c.setPath(t, "g", path.poses, false, "", path.dirs, req->seq);
  std::string end;
  for (int k = 1; k <= 20 && end.empty(); ++k)  // the robot now stands at the goal with the heading right
    for (const auto& e : step(c, t + k * 0.05, {1.0, 0, 0.05}, 0.0).events) if (e.state != "ACTIVE") end = e.state;
  EXPECT_EQ(end, "SUCCEEDED");
}

TEST(AckermannUturn, NoShuttleBetweenTwoPlans) {  // the plan from P1 leads to P2, the one from P2 back to P1: at P1 again
  // the robot does not ask a third time but drives on along the path it has
  RppController c(uturn());
  c.setGoal(0.0, "g", 3.0, 0.0, 0.0);
  const DirPath fwd = legs(0, 0, {{0.5, 0, 1}, {0.2, 0, -1}, {3.0, 0, 1}});  // P1 = (0.5, 0) is the first cusp
  c.setPath(0.0, "g", fwd.poses, false, "", fwd.dirs);
  auto request_at = [&](double& t, Pose2D at) -> std::optional<ReplanRequest> {
    for (int k = 1; k <= 30; ++k) {
      t += 0.05;
      const auto o = step(c, t, at, 0.0);
      if (o.replan) return o.replan;
      if (o.v != 0.0) return std::nullopt;  // drove on without asking
    }
    return std::nullopt;
  };
  double t = 0;
  auto r1 = request_at(t, {0.5, 0, 0});
  ASSERT_TRUE(r1);
  const DirPath to_p2 = legs(0.5, 0, {{0.8, 0, 1}, {0.5, 0, -1}, {3.0, 0, 1}});  // P2 = (0.8, 0)
  c.setPath(t, "g", to_p2.poses, false, "", to_p2.dirs, r1->seq);
  auto r2 = request_at(t, {0.8, 0, 0});
  ASSERT_TRUE(r2);
  const DirPath to_p1 = legs(0.8, 0, {{0.5, 0, -1}, {3.0, 0, 1}});  // back to P1, then on to the goal
  c.setPath(t, "g", to_p1.poses, false, "", to_p1.dirs, r2->seq);
  EXPECT_FALSE(request_at(t, {0.5, 0, 0}));  // P1 again: no third request
  EXPECT_EQ(c.replanRequests(), 2);
}

TEST(AckermannUturn, StoppedAtCuspWithinGoalToleranceSucceeds) {  // the path would go on, but the robot is at the goal
  RppController c(uturn());
  c.setGoal(0.0, "g", 0.95, 0.0, 0.05);
  const DirPath p = legs(0, 0, {{1.2, 0, 1}, {0.7, 0, -1}, {0.95, 0, 1}});
  c.setPath(0.0, "g", p.poses, false, "", p.dirs);
  std::string end;
  for (int k = 0; k <= 40 && end.empty(); ++k)  // the robot stands at the first cusp (1.2, 0): 0.25 m off the goal
    for (const auto& e : step(c, k * 0.05, {1.2, 0, 0}, 0.0).events) if (e.state != "ACTIVE") end = e.state;
  EXPECT_TRUE(end.empty());
  RppController d(uturn());
  d.setGoal(0.0, "g", 1.17, 0.0, 0.05);  // (the test parameters: 0.05 m / 0.1396 rad)
  const DirPath q = legs(0, 0, {{1.2, 0, 1}, {0.7, 0, -1}, {1.17, 0, 1}});
  d.setPath(0.0, "g", q.poses, false, "", q.dirs);
  bool replan = false;
  for (int k = 0; k <= 40 && end.empty(); ++k) {  // now the goal is 0.03 m from the cusp, heading 0.05 rad off
    const auto o = step(d, k * 0.05, {1.2, 0, 0}, 0.0);
    replan |= o.replan.has_value();
    for (const auto& e : o.events) if (e.state != "ACTIVE") end = e.state;
  }
  EXPECT_EQ(end, "SUCCEEDED");
  EXPECT_FALSE(replan);
}

TEST(Ackermann, SelfFilterIgnoresBodyPoints) {  // Hunter SE 2026-11-29: the scan sees the car's own rear edge
  // Tracer outline (rear edge x -0.31), stop zone +0.10. Body points: 4 just behind / inside the rear edge, in separate
  // bins. Without self_filter they stop a reverse leg (collision_stop: 4 > 3 points); one alone still stops it
  // (collision_ahead: inside the reverse sweep). With self_filter = the outline grown by 0.05 they are ignored, while
  // real points 0.08 m behind (outside the self-filter, inside the stop zone) still stop it.
  const std::vector<std::array<double, 2>> body = {{-0.33, -0.10}, {-0.32, -0.12}, {-0.30, -0.14}, {-0.34, -0.19}};
  const std::vector<std::array<double, 2>> real = {{-0.39, 0.10}, {-0.39, 0.05}, {-0.39, -0.05}, {-0.39, -0.10}};
  auto drive = [](const ControllerParams& params, const std::vector<std::array<double, 2>>& pts) {
    RppController c(params);
    c.setGoal(0.0, "g1", -2.0, 0.0, 0.0);
    const auto p = legs(0, 0, {{-2.0, 0, -1}});
    c.setPath(0.0, "g1", p.poses, false, "", p.dirs);
    c.onScan(0.0, scanOf(pts));
    return c.update(0.0, {0, 0, 0}, 0.0);
  };
  auto params = ackermann();
  ASSERT_TRUE(params.self_filter.empty());  // off unless the profile asks (Tracer unchanged)
  EXPECT_EQ(drive(params, body).why, "collision_stop");
  EXPECT_EQ(drive(params, {body[0]}).why, "collision_ahead");
  params.self_filter = {{0.14, 0.25}, {0.14, -0.25}, {-0.36, -0.25}, {-0.36, 0.25}};
  const auto o = drive(params, body);
  EXPECT_EQ(o.why, "follow"); EXPECT_LT(o.v, 0.0);
  EXPECT_EQ(drive(params, real).why, "collision_stop");
  EXPECT_EQ(drive(params, {real[0]}).why, "collision_ahead");
  // loaded from JSON; fewer than 3 vertices is a load error
  const std::string f = ::testing::TempDir() + "/rpp_self_filter.json";
  { std::ofstream(f) << R"({"footprint": [[0.1, 0.1], [0.1, -0.1], [-0.1, -0.1]], "self_filter": [[0, 0], [1, 0]]})"; }
  ControllerParams q; std::string err;
  EXPECT_FALSE(loadControllerParams(f, q, err));
  EXPECT_NE(err.find("self_filter"), std::string::npos) << err;
  { std::ofstream(f) << R"({"footprint": [[0.1, 0.1], [0.1, -0.1], [-0.1, -0.1]], "self_filter": [[0.2, 0.2], [0.2, -0.2], [-0.2, -0.2]]})"; }
  ControllerParams r;
  ASSERT_TRUE(loadControllerParams(f, r, err)) << err;
  EXPECT_EQ(r.self_filter.size(), 3u);
}

// --- carrot_extend (docs/superpowers/plans/2026-11-29-uturn.md "近目标短动作"): the carrot past a segment's end ---
namespace {
// one update 0.1 m before the cusp of kFwdBack-like legs (forward to (1, 0), back to (0.5, 0)), `lat` m to the left
RppController::Output nearCusp(bool extend, double lat, double yaw = 0.0) {
  auto p = ackermann();
  p.carrot_extend = extend;
  RppController c(p);
  c.setGoal(0.0, "g1", 0.5, 0.0, 0.0);
  const auto path = legs(0, 0, {{1, 0, 1}, {0.5, 0, -1}});
  c.setPath(0.0, "g1", path.poses, false, "", path.dirs);
  c.onScan(0.0, scanOf({}));
  return c.update(0.0, {0.9, lat, yaw}, 0.0);
}
}  // namespace

TEST(AckermannNearGoal, CarrotExtendDefaultOffAndLoads) {
  EXPECT_FALSE(tracer().carrot_extend);
  EXPECT_FALSE(ackermann().carrot_extend);
  const std::string f = ::testing::TempDir() + "/rpp_carrot_extend.json";
  { std::ofstream(f) << R"({"use_collision_detection": false, "carrot_extend": true})"; }
  ControllerParams p; std::string err;
  ASSERT_TRUE(loadControllerParams(f, p, err)) << err;
  EXPECT_TRUE(p.carrot_extend);
  std::remove(f.c_str());
}

TEST(AckermannNearGoal, CarrotAtCuspTurnsCmNoiseIntoFullLock) {  // the old behaviour, kept with the key off
  const auto o = nearCusp(false, 0.01);    // 1 cm left of the path, 0.1 m before the cusp: 2 * -0.01 / 0.0101 = -2
  ASSERT_EQ(o.why, "follow");
  EXPECT_NEAR(o.w / o.v, -1.0 / 1.9, 1e-9);  // clamped to the curvature limit: full lock to the right
  const auto o2 = nearCusp(false, -0.01);
  EXPECT_NEAR(o2.w / o2.v, 1.0 / 1.9, 1e-9);  // and 2 cm further over, full lock to the left
}

TEST(AckermannNearGoal, ExtendedCarrotKeepsCurvatureBounded) {
  // the carrot on the line y = 0 past the cusp, 0.3 m (min lookahead) from the robot: 2 * -0.01 / 0.09 = -0.22
  const auto o = nearCusp(true, 0.01);
  ASSERT_EQ(o.why, "follow");
  EXPECT_GT(o.v, 0.0);
  EXPECT_NEAR(o.w / o.v, -2.0 * 0.01 / 0.09, 1e-3);
  const auto o2 = nearCusp(true, -0.01);
  EXPECT_NEAR(o2.w / o2.v, 2.0 * 0.01 / 0.09, 1e-3);
  // on the path but 0.1 rad off its heading: it turns back toward the end's heading (right)
  const auto o3 = nearCusp(true, 0.0, 0.1);
  EXPECT_LT(o3.w / o3.v, -0.5);
}

TEST(AckermannNearGoal, ExtendedCarrotReverseSegment) {  // a reverse segment: the carrot goes on behind the robot
  auto p = ackermann();
  p.carrot_extend = true;
  RppController c(p);
  c.setGoal(0.0, "g1", -1.0, 0.0, 0.0);
  const auto path = legs(0, 0, {{-1, 0, -1}});
  c.setPath(0.0, "g1", path.poses, false, "", path.dirs);
  c.onScan(0.0, scanOf({}));
  const auto o = c.update(0.0, {-0.9, 0.01, 0.0}, 0.0);   // 0.1 m before the goal, 1 cm left
  ASSERT_EQ(o.why, "follow");
  EXPECT_LT(o.v, 0.0);
  EXPECT_NEAR(o.w / o.v, -2.0 * 0.01 / 0.09, 1e-3);  // carrot near (-1.2, 0): cy = -0.01 in the base frame
}

TEST(AckermannNearGoal, CuspAndGoalUnchangedWithExtend) {  // the stop at the cusp, the dwell and the goal still work
  auto p = ackermann();
  p.carrot_extend = true;
  RppController c(p);
  c.setGoal(0.0, "g1", 0.5, 0.0, 0.0);
  const auto r = loopAck(c, {0, 0, 0}, legs(0, 0, {{1, 0, 1}, {0.5, 0, -1}}), "g1", 40);
  size_t rev = 0;
  while (rev < r.steps.size() && r.steps[rev].v >= 0.0) ++rev;
  ASSERT_LT(rev, r.steps.size()) << "never reversed";
  size_t stop = rev;
  while (stop > 0 && r.steps[stop - 1].v == 0.0) --stop;
  EXPECT_GE(r.steps[rev].t - r.steps[stop].t, 0.5);
  EXPECT_TRUE(hasEvent(r, "SUCCEEDED"));
  EXPECT_LE(std::hypot(r.pose.x - 0.5, r.pose.y), 0.05);
}

// --- feedback_tracking (docs/superpowers/plans/2026-11-29-uturn.md "近目标短动作二"): rear-wheel feedback ---
namespace {
ControllerParams feedback() {
  auto p = ackermann();
  p.feedback_tracking = true;  // gains: the code defaults (3 / 4 / 0.4 s, as tools/profile renders)
  return p;
}
// an arc of radius R from (0, 0, heading 0), turning left, `len` m, 0.1 m poses, driven in dir (reverse: the car
// faces +x and backs along the arc mirrored to -x)
DirPath arc(double R, double len, int dir) {
  DirPath p;
  const int n = static_cast<int>(std::ceil(len / 0.1));
  for (int i = 0; i <= n; ++i) {
    const double a = len * i / n / R;
    p.poses.push_back({dir * R * std::sin(a), R * (1 - std::cos(a))});
    p.dirs.push_back(dir);
  }
  return p;
}
RppController::Output once(const ControllerParams& p, const DirPath& path, Pose2D pose, double v = 0.0) {
  RppController c(p);
  const auto& e = path.poses.back();
  c.setGoal(0.0, "g1", e[0], e[1], 0.0);
  c.setPath(0.0, "g1", path.poses, false, "", path.dirs);
  c.onScan(0.0, scanOf({}));
  return c.update(0.0, pose, v);
}
}  // namespace

TEST(AckermannNearGoal, FeedbackTrackingDefaultOffAndLoads) {
  EXPECT_FALSE(tracer().feedback_tracking);
  EXPECT_FALSE(ackermann().feedback_tracking);
  const std::string f = ::testing::TempDir() + "/rpp_feedback.json";
  { std::ofstream(f) << R"({"use_collision_detection": false, "allow_reversing": true, "feedback_tracking": true,
                           "feedback_k_heading": 2.5, "feedback_k_lateral": 3.0, "feedback_preview_s": 0.3})"; }
  ControllerParams p; std::string err;
  ASSERT_TRUE(loadControllerParams(f, p, err)) << err;
  EXPECT_TRUE(p.feedback_tracking);
  EXPECT_DOUBLE_EQ(p.feedback_k_heading, 2.5);
  EXPECT_DOUBLE_EQ(p.feedback_k_lateral, 3.0);
  EXPECT_DOUBLE_EQ(p.feedback_preview_s, 0.3);
  { std::ofstream(f) << R"({"use_collision_detection": false, "feedback_tracking": true})"; }
  p = ControllerParams();
  EXPECT_FALSE(loadControllerParams(f, p, err));  // needs the Ackermann segment mode
  EXPECT_NE(err.find("allow_reversing"), std::string::npos) << err;
  { std::ofstream(f) << R"({"use_collision_detection": false, "allow_reversing": true, "feedback_k_lateral": -1})"; }
  p = ControllerParams();
  EXPECT_FALSE(loadControllerParams(f, p, err));
  std::remove(f.c_str());
}

TEST(AckermannNearGoal, FeedbackLateralNoiseStaysSmall) {  // 2 cm left of a straight segment, on its heading
  const auto path = legs(0, 0, {{1, 0, 1}});
  const auto o = once(feedback(), path, {0.5, 0.02, 0.0});
  ASSERT_EQ(o.why, "follow");
  EXPECT_NEAR(o.w / o.v, -4.0 * 0.02, 1e-6);  // -k_lateral * e: a 0.08 1/m nudge, not the carrot's lock-to-lock
  const auto r = once(feedback(), legs(0, 0, {{-1, 0, -1}}), {-0.5, 0.02, 0.0});  // reverse: the same sign of curvature
  ASSERT_EQ(r.why, "follow");
  EXPECT_LT(r.v, 0.0);
  EXPECT_NEAR(r.w / r.v, -4.0 * 0.02, 1e-6);
}

TEST(AckermannNearGoal, FeedbackHeadingErrorTurnsBack) {  // on the path, 0.05 rad left of its heading
  const auto f = once(feedback(), legs(0, 0, {{1, 0, 1}}), {0.5, 0.0, 0.05});
  EXPECT_NEAR(f.w / f.v, -3.0 * 0.05, 1e-6);   // forward: turn right
  const auto r = once(feedback(), legs(0, 0, {{-1, 0, -1}}), {-0.5, 0.0, 0.05});
  EXPECT_NEAR(r.w / r.v, +3.0 * 0.05, 1e-6);   // reverse: the other way (the heading follows w = v * curvature)
}

TEST(AckermannNearGoal, FeedbackFeedforwardIsThePathCurvature) {  // on an arc of R 2.5 at its heading: about 1 / 2.5
  const auto path = arc(2.5, 0.8, 1);
  const double a = 0.3 / 2.5;
  const auto o = once(feedback(), path, {2.5 * std::sin(a), 2.5 * (1 - std::cos(a)), a});
  ASSERT_EQ(o.why, "follow");
  EXPECT_NEAR(o.w / o.v, 0.4, 0.03);
  const auto r = once(feedback(), arc(2.5, 0.8, -1), {-2.5 * std::sin(a), 2.5 * (1 - std::cos(a)), -a});
  ASSERT_EQ(r.why, "follow");
  EXPECT_LT(r.v, 0.0);
  EXPECT_NEAR(r.w / r.v, 0.4, 0.03);  // backing along the arc turns the car's heading by v * curvature (< 0)
}

TEST(AckermannNearGoal, FeedbackShortArcReachesItsHeading) {  // a 0.4 m arc at R 2.0: 11.5 deg, closed loop
  for (int dir : {1, -1}) {
    RppController c(feedback());
    const auto path = arc(2.0, 0.4, dir);
    const auto& e = path.poses.back();
    const double yaw_end = dir * 0.4 / 2.0;
    c.setGoal(0.0, "g1", e[0], e[1], yaw_end);
    const auto r = loopAck(c, {0, 0, 0}, path, "g1", 20);
    EXPECT_TRUE(hasEvent(r, "SUCCEEDED")) << "dir " << dir;
    EXPECT_NEAR(r.pose.yaw, yaw_end, 0.03) << "dir " << dir;
    EXPECT_LE(std::hypot(r.pose.x - e[0], r.pose.y - e[1]), 0.10) << "dir " << dir;
  }
}

// Review 2026-11-29 (Codex): a user's cancel of goal A that arrives after goal B must not end B.
TEST(Rpp, CancelNamingAnEarlierGoalIgnored) {
  RppController c(tracer());
  c.setGoal(0.0, "g1", 2.0, 0.0, 0.0);
  c.setGoal(0.1, "g2", 2.0, 0.0, 0.0); c.setPath(0.1, "g2", line(0, 0, 2, 0), false, ""); c.onScan(0.1, scanOf({}));
  c.update(0.1, {0, 0, 0}, 0.0);
  c.cancel(0.15, "user", "g1");
  auto o = c.update(0.15, {0, 0, 0}, 0.0);
  EXPECT_TRUE(o.events.empty()); EXPECT_GT(o.v, 0.0);
  c.cancel(0.2, "user", "g2");
  o = c.update(0.2, {0, 0, 0}, 0.0);
  ASSERT_EQ(o.events.size(), 1u);
  EXPECT_EQ(o.events[0].id, "g2"); EXPECT_EQ(o.events[0].state, "CANCELED"); EXPECT_EQ(o.events[0].reason, "user");
  EXPECT_EQ(o.v, 0.0);
}

TEST(Rpp, CancelNamingTheGoalEndsItsResend) {
  RppController c(tracer());
  c.setGoal(0.0, "g1-r1", 2.0, 0.0, 0.0); c.setPath(0.0, "g1-r1", line(0, 0, 2, 0), false, ""); c.onScan(0.0, scanOf({}));
  c.update(0.0, {0, 0, 0}, 0.0);
  c.cancel(0.05, "user", "g1");
  const auto o = c.update(0.05, {0, 0, 0}, 0.0);
  ASSERT_EQ(o.events.size(), 1u); EXPECT_EQ(o.events[0].id, "g1-r1"); EXPECT_EQ(o.events[0].state, "CANCELED");
}

TEST(Rpp, SameGoal) {
  EXPECT_TRUE(sameGoal("g1", "g1")); EXPECT_TRUE(sameGoal("g1-r2", "g1")); EXPECT_TRUE(sameGoal("dock-r2", "dock-r2"));
  EXPECT_TRUE(sameGoal("dock-r2-r1", "dock-r2"));
  EXPECT_FALSE(sameGoal("g1", "g1-r2")); EXPECT_FALSE(sameGoal("g1-r", "g1")); EXPECT_FALSE(sameGoal("g10", "g1"));
  EXPECT_FALSE(sameGoal("g1-rx", "g1")); EXPECT_FALSE(sameGoal("", "g1")); EXPECT_FALSE(sameGoal("g1", ""));
}

namespace {
nlohmann::json executionMeta(const std::string& id) {
  return {{"robot_id","r1"},{"resource","base"},{"task_id","task-A"},{"backend_goal_id",id},
          {"backend_instance","nav-instance"},{"control_epoch","2"},{"boot_id","boot-A"},
          {"hard_deadline_ns","1000000000"},{"limits",{{"linear_speed_m_s",0.2},{"angular_speed_rad_s",0.3}}}};
}
}

TEST(RppController, ExecutionReplayKeepsTrackingAndTerminalCannotRestart) {
  auto p=tracer(); p.scan_timeout_s=0; p.use_collision_detection=false;
  RppController c(p); auto execution=executionMeta("dock-r2");
  ASSERT_TRUE(c.setGoal(0.0,"dock-r2",2.0,0.0,std::nullopt,execution));
  c.setPath(0.0,"dock-r2",line(0,0,2,0),false,"",{},-1,execution);
  auto first=c.update(0.0,{0,0,0},0.0); ASSERT_GT(first.v,0.0);
  EXPECT_EQ(first.execution,execution); ASSERT_FALSE(first.events.empty());
  EXPECT_EQ(first.events.back().execution,execution);
  EXPECT_FALSE(c.setGoal(0.1,"dock-r2",2.0,0.0,std::nullopt,execution));
  auto next=c.update(0.1,{0,0,0},0.0); EXPECT_GT(next.v,0.0); EXPECT_TRUE(next.events.empty());
  auto wrong=execution; wrong["control_epoch"]="1";
  c.cancel(0.2,"user","dock-r2",wrong); EXPECT_TRUE(c.active());
  c.cancel(0.2,"user","dock",execution); EXPECT_TRUE(c.active());
  c.cancel(0.3,"user","dock-r2",execution); EXPECT_FALSE(c.active());
  EXPECT_FALSE(c.setGoal(0.4,"dock-r2",2.0,0.0,std::nullopt,execution));
  EXPECT_FALSE(c.active());
}
TEST(RppController, ExecutionRejectsStalePathAndUnscopedGoal) {
  auto p=tracer(); p.scan_timeout_s=0; p.use_collision_detection=false;
  RppController c(p); auto execution=executionMeta("A");
  ASSERT_TRUE(c.setGoal(0.0,"A",2,0,std::nullopt,execution));
  auto old=execution; old["control_epoch"]="1";
  c.setPath(0.0,"A",line(0,0,2,0),false,"",{},-1,old);
  EXPECT_DOUBLE_EQ(c.update(0.0,{0,0,0},0).v,0.0);
  EXPECT_FALSE(c.setGoal(0.1,"legacy",3,0,std::nullopt));
  EXPECT_EQ(c.goalId(),"A");
}

TEST(RppController, ExecutionCancelBeforeGoalRetiresTheDelayedTarget) {
  RppController c(tracer());auto b=executionMeta("B");auto a=executionMeta("A");
  ASSERT_TRUE(c.setGoal(0.0,"B",2,0,std::nullopt,b));
  c.cancel(0.1,"user","A",a);ASSERT_TRUE(c.active());EXPECT_EQ(c.goalId(),"B");
  EXPECT_FALSE(c.setGoal(0.2,"A",1,0,std::nullopt,a));
  EXPECT_EQ(c.goalId(),"B");
}
TEST(RppController, ExecutionOlderEpochGoalCannotPreemptCurrentTask) {
  RppController c(tracer());auto b=executionMeta("B");b["control_epoch"]="3";
  ASSERT_TRUE(c.setGoal(0.0,"B",2,0,std::nullopt,b));
  auto old=executionMeta("unseen-old");
  EXPECT_FALSE(c.setGoal(0.1,"unseen-old",1,0,std::nullopt,old));
  EXPECT_EQ(c.goalId(),"B");
}

TEST(ExecutionArrival, ResultCapturesFinalPoseGoalAndConfiguredTolerance) {
  auto p=tracer();p.use_collision_detection=false;p.xy_goal_tolerance=.12;
  RppController ctl(p);
  ASSERT_TRUE(ctl.setGoal(0,"arrival",1,0,std::nullopt));
  ctl.setPath(0,"arrival",line(0,0,1,0),false,"");
  ctl.onScan(0,scanOf({}));
  auto out=ctl.update(.01,{.95,0,.7},0,.01);
  auto event=std::find_if(out.events.begin(),out.events.end(),[](const auto& e){return e.state=="SUCCEEDED";});
  ASSERT_NE(event,out.events.end());
  EXPECT_EQ(event->result["goal"]["x"],1);
  EXPECT_TRUE(event->result["goal"]["yaw"].is_null());
  EXPECT_EQ(event->result["final_pose"]["x"],.95);
  EXPECT_EQ(event->result["final_pose"]["yaw"],.7);
  EXPECT_EQ(event->result["tolerance"]["position_m"],.12);
}

// P4B shakedown 3: Hybrid A* ends its path on its 0.05 m grid, 1.4-2.2 cm from the requested goal. The goal checker
// latched on the path end (Nav2 end_pose_) 0.093 m from it, i.e. 0.104 m from the requested goal, and reported that
// pose; the SDK checks the reported pose against the requested goal and rejected the arrival. An SDK goal now succeeds
// only while the reported pose is within the tolerance of the requested goal too; legacy goals keep the path end
// (SucceedsAtSnappedPathEnd).
namespace {
const GoalEvent* succeeded(const RppController::Output& o) {
  for (const auto& e : o.events) if (e.state == "SUCCEEDED") return &e;
  return nullptr;
}
void expectReportedPoseWithinTolerance(const GoalEvent& e) {
  const auto& g = e.result["goal"]; const auto& f = e.result["final_pose"];
  EXPECT_LE(std::hypot(g["x"].get<double>() - f["x"].get<double>(), g["y"].get<double>() - f["y"].get<double>()),
            e.result["tolerance"]["position_m"].get<double>());
}
}  // namespace
TEST(ExecutionArrival, SdkGoalLatchesOnlyWithinToleranceOfTheRequestedGoal) {
  auto p = tracer(); p.use_collision_detection = false; p.scan_timeout_s = 0; p.xy_goal_tolerance = 0.1;
  RppController c(p); const auto execution = executionMeta("off-grid");
  ASSERT_TRUE(c.setGoal(0, "off-grid", 2.0, 0.0, 0.0, execution));
  c.setPath(0, "off-grid", line(0, 0, 1.986, 0), false, "", {}, -1, execution);
  EXPECT_EQ(succeeded(c.update(0.05, {1.89, 0, 0}, 0.2, 0.05)), nullptr);  // 0.096 m from the path end, 0.110 m from the goal
  const auto late = c.update(0.10, {1.905, 0, 0}, 0.2, 0.10);              // 0.081 m from the path end, 0.095 m from the goal
  ASSERT_NE(succeeded(late), nullptr);
  expectReportedPoseWithinTolerance(*succeeded(late));
}
TEST(ExecutionArrival, SdkGoalDriftAfterTheLatchDoesNotSucceed) {  // in-place final heading: the latched pose drifts away
  auto p = tracer(); p.use_collision_detection = false; p.scan_timeout_s = 0; p.xy_goal_tolerance = 0.1;
  p.final_heading_in_place = true;
  RppController c(p); const auto execution = executionMeta("drift");
  ASSERT_TRUE(c.setGoal(0, "drift", 2.0, 0.0, 1.0, execution));
  c.setPath(0, "drift", line(0, 0, 2.0, 0), false, "", {}, -1, execution);
  EXPECT_EQ(succeeded(c.update(0.05, {1.92, 0, 0}, 0.0, 0.05)), nullptr);  // within 0.1 m, heading 1 rad off: latched, rotating
  const auto drifted = c.update(0.10, {1.88, 0, 1.0}, 0.0, 0.10);          // heading reached, but 0.12 m from the goal
  if (const auto* e = succeeded(drifted)) expectReportedPoseWithinTolerance(*e);
  EXPECT_EQ(succeeded(drifted), nullptr);
}
TEST(ExecutionArrival, SdkGoalStoppedAtCuspNearThePathEndButNotTheGoalDoesNotSucceed) {
  RppController c(uturn()); const auto execution = executionMeta("cusp");  // tolerance 0.05 m
  ASSERT_TRUE(c.setGoal(0.0, "cusp", 1.13, 0.0, 0.05, execution));
  const DirPath q = legs(0, 0, {{1.2, 0, 1}, {0.7, 0, -1}, {1.17, 0, 1}});  // the path ends 0.04 m from the goal
  c.setPath(0.0, "cusp", q.poses, false, "", q.dirs, -1, execution);
  for (int k = 0; k <= 40; ++k) {  // at the cusp (1.2, 0): 0.03 m from the path end, 0.07 m from the requested goal
    const auto o = step(c, k * 0.05, {1.2, 0, 0}, 0.0);
    if (const auto* e = succeeded(o)) { expectReportedPoseWithinTolerance(*e); ADD_FAILURE() << "succeeded at t " << k * 0.05; break; }
  }
}
