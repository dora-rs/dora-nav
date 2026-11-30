// Start escape (hybrid_planner.h): a start whose planning footprint (the body grown by the stop zone and the planning
// clearance) collides, but whose start_escape_footprint (the body grown by the stop zone only) is clear, is planned
// from. Real-car case: the Hunter SE on 2026-11-30 (hunter-nav log 20261130_073133, goal B from C's end), the cusp
// replans 18 and 19 near the left long wall were start_in_lethal and the goal ended ABORTED no_progress; the map is
// the site's grid (test/data/area_3p2x4p6_20261127, a copy of the Xavier's maps/area_3p2x4p6_20261127/site).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "hybrid_config.h"
#include "hybrid_core.h"
#include "hybrid_planner.h"

using namespace hybrid_astar;
using nav_costmap::OccupancyGrid;
using nav_costmap::Pose2D;

namespace {
const double kDeg = 3.14159265358979323846 / 180.0;
using Polygon = std::vector<std::array<double, 2>>;

// base.footprint grown by m (each vertex moved out along both axes, as tools/profile _grow does for a rectangle)
Polygon grown(double m) {
  const Polygon body = {{0.67, 0.32}, {0.67, -0.32}, {-0.15, -0.32}, {-0.15, 0.32}};
  Polygon out;
  for (const auto& v : body) out.push_back({v[0] + std::copysign(m, v[0]), v[1] + std::copysign(m, v[1])});
  return out;
}

// apps/hunter/gen/hybrid_astar.json as rendered for hunter_se (stop_zone_margin 0.10, plan_clearance 0.05,
// change_penalty 3.0), with the start escape on or off.
HybridConfig hunter(bool escape) {
  HybridConfig c;
  c.footprint = grown(0.15);
  c.minimum_turning_radius = 2.0379426653361965;
  c.change_penalty = 3.0;
  if (escape) c.start_escape_footprint = grown(0.10);
  return c;
}

OccupancyGrid siteMap() {
  OccupancyGrid g;
  std::string err;
  EXPECT_TRUE(nav_costmap::loadMapYaml(std::string(HYBRID_ASTAR_DIR) + "/test/data/area_3p2x4p6_20261127/map.yaml",
                                       g, err))
      << err;
  return g;
}

// The box of test_hybrid_planner.cpp: inner free x in [0, 4.6], y in [0, 3.2], walls 0.10 m, unknown outside.
OccupancyGrid box() {
  OccupancyGrid g;
  g.resolution = 0.05; g.origin_x = -0.35; g.origin_y = -0.35; g.width = 106; g.height = 78;
  g.data.assign(static_cast<size_t>(g.width) * g.height, -1);
  for (int j = 0; j < g.height; ++j)
    for (int i = 0; i < g.width; ++i) {
      const double x = g.origin_x + (i + 0.5) * g.resolution, y = g.origin_y + (j + 0.5) * g.resolution;
      const bool inner = x > 0 && x < 4.6 && y > 0 && y < 3.2;
      const bool walled = x > -0.10 && x < 4.70 && y > -0.10 && y < 3.30;
      g.at(i, j) = inner ? 0 : walled ? 100 : -1;
    }
  return g;
}

Pose2D deg(double x, double y, double yaw_deg) { return {x, y, yaw_deg * kDeg}; }

const Pose2D kGoalB = deg(2.39, 0.83, 2.9);
// the car when the replans failed (map_base at the requests) and the pose the task names
const Pose2D kReplan18 = deg(2.19, 0.888, 21.4), kReplan19 = deg(1.966, 0.831, 27.7), kStuck = deg(2.05, 0.86, 25.0);

// Collision of a footprint at a pose by the planner's rule (on the static map).
bool collides(const OccupancyGrid& map, const Polygon& fp, const Pose2D& q) {
  HybridPlanner p(hunter(false), map);
  return p.collides(fp, q);
}

double dist(const PathPose& a, const Pose2D& b) { return std::hypot(a.x - b.x, a.y - b.y); }

// Every pose escape-clear; every pose beyond start_escape_m (plus a cell, the search's poses are float cells) from
// the start clear with the planning footprint.
void checkEscapePath(const char* name, const OccupancyGrid& map, const HybridConfig& c, const Pose2D& start,
                     const HybridResult& r) {
  ASSERT_TRUE(r.ok) << name << ": " << r.reason;
  EXPECT_TRUE(r.start_escape) << name;
  int relaxed = 0;
  for (size_t i = 0; i < r.poses.size(); ++i) {
    const Pose2D q{r.poses[i].x, r.poses[i].y, r.poses[i].yaw};
    EXPECT_FALSE(collides(map, c.start_escape_footprint, q)) << name << " pose " << i;
    if (collides(map, c.footprint, q)) {
      ++relaxed;
      EXPECT_LE(dist(r.poses[i], start), c.start_escape_m + 0.05) << name << " pose " << i;
    }
  }
  std::printf("  %-9s %3zu poses, %d in the margin, %6d iterations, %6.1f ms\n", name, r.poses.size(), relaxed,
              r.iterations, r.time_s * 1e3);
}
}  // namespace

// The real-car poses: the planning footprint collides with the site map (start_in_lethal without the escape), the
// stop-zone footprint does not.
TEST(StartEscape, RealCarPosesAreInThePlanningMarginOnly) {
  const OccupancyGrid map = siteMap();
  for (const Pose2D& q : {kReplan18, kReplan19, kStuck}) {
    EXPECT_TRUE(collides(map, grown(0.15), q)) << q.x << ", " << q.y;
    EXPECT_FALSE(collides(map, grown(0.10), q)) << q.x << ", " << q.y;
    HybridPlanner off(hunter(false), map);
    EXPECT_EQ(off.plan(q, kGoalB).reason, "start_in_lethal") << q.x << ", " << q.y;
  }
}

// The fix: from each real-car pose the planner plans to B; the path leaves the margin within start_escape_m.
TEST(StartEscape, RealCarPosesPlanToB) {
  const OccupancyGrid map = siteMap();
  const HybridConfig c = hunter(true);
  HybridPlanner p(c, map);
  const char* names[] = {"replan18", "replan19", "stuck"};
  int k = 0;
  for (const Pose2D& q : {kReplan18, kReplan19, kStuck}) {
    const auto r = p.plan(q, kGoalB);
    ASSERT_NO_FATAL_FAILURE(checkEscapePath(names[k++], map, c, q, r));
    EXPECT_LE(std::hypot(r.poses.back().x - kGoalB.x, r.poses.back().y - kGoalB.y), 0.10);
  }
}

// C's real end pose (B's start on the car) is not in the margin: the plan is the one without the escape, unflagged.
TEST(StartEscape, StartClearOfTheMarginIsUnchanged) {
  const OccupancyGrid map = siteMap();
  const Pose2D c_end = deg(1.233, 0.312, 99.3);
  HybridPlanner on(hunter(true), map), off(hunter(false), map);
  const auto a = on.plan(c_end, kGoalB), b = off.plan(c_end, kGoalB);
  ASSERT_TRUE(a.ok) << a.reason;
  ASSERT_TRUE(b.ok) << b.reason;
  EXPECT_FALSE(a.start_escape);
  ASSERT_EQ(a.poses.size(), b.poses.size());
  for (size_t i = 0; i < a.poses.size(); ++i) {
    EXPECT_EQ(a.poses[i].x, b.poses[i].x);
    EXPECT_EQ(a.poses[i].y, b.poses[i].y);
    EXPECT_EQ(a.poses[i].yaw, b.poses[i].yaw);
    EXPECT_EQ(a.poses[i].dir, b.poses[i].dir);
  }
  EXPECT_EQ(a.iterations, b.iterations);
}

// In the box, parallel to the top wall (inner edge y = 3.2): the body's left side 0.12 m from it is in the planning
// margin (0.15) but not in the stop zone (0.10): planned out. 0.07 m from it the stop zone collides: still refused.
TEST(StartEscape, BoxWallMarginPlansStopZoneRefuses) {
  const OccupancyGrid map = box();
  const HybridConfig c = hunter(true);
  HybridPlanner p(c, map);
  const Pose2D in_margin{1.5, 3.2 - 0.32 - 0.12, 0.0}, in_zone{1.5, 3.2 - 0.32 - 0.07, 0.0}, goal{3.0, 1.6, 0.0};
  const auto r = p.plan(in_margin, goal);
  ASSERT_NO_FATAL_FAILURE(checkEscapePath("box", map, c, in_margin, r));
  // never deeper into the margin than at the start: the planning footprint's top (max y over its vertices) at a pose
  // in the margin stays below the start's plus a cell (the guard counts cells, not distances)
  auto top = [&](const PathPose& q) {
    double m = -1e9;
    for (const auto& v : c.footprint) m = std::max(m, q.y + v[0] * std::sin(q.yaw) + v[1] * std::cos(q.yaw));
    return m;
  };
  const double top0 = top(r.poses.front());
  for (size_t i = 0; i < r.poses.size(); ++i)
    if (collides(map, c.footprint, {r.poses[i].x, r.poses[i].y, r.poses[i].yaw}))
      EXPECT_LE(top(r.poses[i]), top0 + 0.05) << "pose " << i;
  EXPECT_EQ(p.plan(in_zone, goal).reason, "start_in_lethal");
  HybridPlanner off(hunter(false), map);
  EXPECT_EQ(off.plan(in_margin, goal).reason, "start_in_lethal");
}

// start_escape_m 0 turns it off; a goal in the margin is still goal_blocked (the escape is for the start only).
TEST(StartEscape, OffAtZeroAndNeverForTheGoal) {
  const OccupancyGrid map = box();
  HybridConfig c = hunter(true);
  const Pose2D in_margin{1.5, 3.2 - 0.32 - 0.12, 0.0};
  c.start_escape_m = 0;
  HybridPlanner off(c, map);
  EXPECT_EQ(off.plan(in_margin, {3.0, 1.6, 0.0}).reason, "start_in_lethal");
  HybridPlanner on(hunter(true), map);
  EXPECT_EQ(on.plan({3.0, 1.6, 0.0}, {2.0, 3.2 - 0.32 - 0.12, 0.0}).reason, "goal_blocked");
}

// A scan obstacle in the stop zone at the start keeps it start_in_lethal (the live layer counts like the map).
TEST(StartEscape, ScanPointInTheStopZoneRefuses) {
  const OccupancyGrid map = box();
  HybridPlanner p(hunter(true), map);
  const Pose2D start{1.5, 1.6, 0.0};
  // one return 0.75 m straight ahead of the rear axle: 0.08 m beyond the body's front (0.67), inside the stop zone
  nav_costmap::LaserScan s;
  s.angle_min = -0.01; s.angle_increment = 0.01; s.range_min = 0.05; s.range_max = 10;
  s.ranges = {std::numeric_limits<float>::infinity(), 0.75f, std::numeric_limits<float>::infinity()};
  p.onScan(start, s);
  EXPECT_EQ(p.plan(start, {3.5, 1.6, 0.0}).reason, "start_in_lethal");
}

// HybridCore: the path JSON, the log line and plan_info say when a plan used the start escape.
TEST(StartEscape, CoreFlagsTheEscape) {
  const OccupancyGrid map = siteMap();
  HybridPlanner p(hunter(true), map);
  HybridCore core(p, 0.0, 0.0);
  core.onGoal(0.0, "b", kGoalB.x, kGoalB.y, kGoalB.yaw);
  core.onPose(0.0, kStuck);
  const auto out = core.tick(0.0);
  ASSERT_TRUE(out);
  const auto j = nlohmann::json::parse(*out);
  ASSERT_FALSE(j["error"].get<bool>()) << j.dump();
  EXPECT_TRUE(j.value("start_escape", false));
  EXPECT_NE(describePlan(j, 1.0, 1).find("start escape"), std::string::npos) << describePlan(j, 1.0, 1);
  EXPECT_TRUE(planInfo(j).value("start_escape", false));
  // a start clear of the margin: no key at all (paths as before)
  HybridCore core2(p, 0.0, 0.0);
  core2.onGoal(0.0, "b", kGoalB.x, kGoalB.y, kGoalB.yaw);
  core2.onPose(0.0, deg(1.233, 0.312, 99.3));
  const auto j2 = nlohmann::json::parse(*core2.tick(0.0));
  EXPECT_FALSE(j2.contains("start_escape"));
  EXPECT_EQ(describePlan(j2, 1.0, 1).find("start escape"), std::string::npos);
  EXPECT_FALSE(planInfo(j2).contains("start_escape"));
}

TEST(StartEscape, ConfigKeys) {
  auto write = [](const std::string& name, const nlohmann::json& j) {
    const std::string path = ::testing::TempDir() + name;
    std::ofstream(path) << j.dump();
    return path;
  };
  nlohmann::json j = {{"map_yaml", "m.yaml"}, {"footprint", {{0.5, 0.3}, {0.5, -0.3}, {-0.2, 0.0}}},
                      {"minimum_turning_radius", 1.9}};
  HybridConfig c; std::string err;
  ASSERT_TRUE(loadHybridConfig(write("esc_default.json", j), c, err)) << err;
  EXPECT_TRUE(c.start_escape_footprint.empty());
  EXPECT_DOUBLE_EQ(c.start_escape_m, 1.0);
  j["start_escape_footprint"] = {{0.4, 0.2}, {0.4, -0.2}, {-0.1, 0.0}};
  j["start_escape_m"] = 0.6;
  HybridConfig d;
  ASSERT_TRUE(loadHybridConfig(write("esc_set.json", j), d, err)) << err;
  EXPECT_EQ(d.start_escape_footprint.size(), 3u);
  EXPECT_DOUBLE_EQ(d.start_escape_m, 0.6);
  j["start_escape_footprint"] = {{0.4, 0.2}, {0.4, -0.2}};
  HybridConfig e;
  EXPECT_FALSE(loadHybridConfig(write("esc_two.json", j), e, err));
  EXPECT_NE(err.find("start_escape_footprint"), std::string::npos) << err;
  j["start_escape_footprint"] = nlohmann::json::array();
  j["start_escape_m"] = -0.1;
  HybridConfig f;
  EXPECT_FALSE(loadHybridConfig(write("esc_neg.json", j), f, err));
  EXPECT_NE(err.find("start_escape_m"), std::string::npos) << err;
  // the module default: off
  HybridConfig g;
  loadHybridConfig(std::string(HYBRID_ASTAR_DIR) + "/config/hybrid_astar_default.json", g, err);
  EXPECT_TRUE(g.start_escape_footprint.empty());
}
