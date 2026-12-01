// Final approach (hybrid_planner.h, final_approach_m; docs/superpowers/plans/2026-11-29-uturn.md "近目标短动作二"):
// near the goal Hybrid-A* plans a string of short direction segments; the planner replaces such a path by one to a
// staging pose final_approach_m before the goal and the straight line from there. The Hunter on the site's grid
// (test/data/area_3p2x4p6_20261127), goal C, from the starts of tools/conformance/scenarios/hunter_near_goal.yaml.
#include <cmath>
#include <cstdio>
#include <fstream>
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
Pose2D deg(double x, double y, double yaw_deg) { return {x, y, yaw_deg * kDeg}; }

HybridConfig hunter(double final_approach) {  // apps/hunter/gen/hybrid_astar.json as rendered for hunter_se
  HybridConfig c;
  for (const auto& v : std::vector<std::array<double, 2>>{{0.82, 0.47}, {0.82, -0.47}, {-0.30, -0.47}, {-0.30, 0.47}})
    c.footprint.push_back(v);
  c.minimum_turning_radius = 2.0379426653361965;
  c.change_penalty = 3.0;
  for (const auto& v : std::vector<std::array<double, 2>>{{0.77, 0.42}, {0.77, -0.42}, {-0.25, -0.42}, {-0.25, 0.42}})
    c.start_escape_footprint.push_back(v);
  c.final_approach_m = final_approach;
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

const Pose2D kGoalC = deg(1.21, 0.27, 92.9);
const std::vector<Pose2D> kStarts = {deg(1.346, 0.061, 110.2), deg(1.450, 0.000, 64.9), deg(0.914, -0.043, 76.1),
                                     deg(1.500, 0.261, 116.9)};

struct Shape { int cusps = 0; double last = 0; int last_dir = 0; };
Shape shape(const std::vector<PathPose>& p) {
  Shape s;
  for (size_t i = 2; i < p.size(); ++i) s.cusps += p[i].dir != p[i - 1].dir;
  for (size_t i = p.size(); i-- > 1 && p[i].dir == p.back().dir;)
    s.last += std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
  s.last_dir = p.empty() ? 0 : p.back().dir;
  return s;
}
}  // namespace

TEST(FinalApproach, ConfigDefaultOffAndValidated) {
  EXPECT_DOUBLE_EQ(HybridConfig().final_approach_m, 0.0);
  nlohmann::json j = {{"map_yaml", "m.yaml"}, {"footprint", {{0.5, 0.3}, {0.5, -0.3}, {-0.1, 0.0}}},
                      {"minimum_turning_radius", 2.0}, {"final_approach_m", 0.6}};
  const std::string f = ::testing::TempDir() + "/fa.json";
  { std::ofstream(f) << j.dump(); }
  HybridConfig c; std::string err;
  ASSERT_TRUE(loadHybridConfig(f, c, err)) << err;
  EXPECT_DOUBLE_EQ(c.final_approach_m, 0.6);
  j["final_approach_m"] = -0.1;
  { std::ofstream(f) << j.dump(); }
  EXPECT_FALSE(loadHybridConfig(f, c, err));
  EXPECT_NE(err.find("final_approach_m"), std::string::npos) << err;
  std::remove(f.c_str());
}

// Off: the near-goal paths end with a short segment (the problem); on: with the straight final_approach_m line.
TEST(FinalApproach, NearGoalStartsEndWithTheStraightLine) {
  const OccupancyGrid map = siteMap();
  HybridPlanner off(hunter(0.0), map), on(hunter(0.8), map);
  int short_before = 0;
  for (size_t k = 0; k < kStarts.size(); ++k) {
    const HybridResult a = off.plan(kStarts[k], kGoalC);
    ASSERT_TRUE(a.ok) << k << " " << a.reason;
    EXPECT_FALSE(a.final_approach);
    short_before += shape(a.poses).last < 0.4;
    const HybridResult b = on.plan(kStarts[k], kGoalC);
    ASSERT_TRUE(b.ok) << k << " " << b.reason;
    const Shape s = shape(b.poses);
    std::printf("start %zu: off %zu poses %d cusps last %.2f m; on %zu poses %d cusps last %.2f m dir %d%s\n", k,
                a.poses.size(), shape(a.poses).cusps, shape(a.poses).last, b.poses.size(), s.cusps, s.last, s.last_dir,
                b.final_approach ? " (final approach)" : "");
    if (shape(a.poses).last < 0.4) {
      EXPECT_TRUE(b.final_approach) << k;
      EXPECT_GE(s.last, 0.75) << k;
      // C is near the area's far long wall ahead of it: the approach is forward, from behind
      EXPECT_EQ(s.last_dir, 1) << k;
      EXPECT_NEAR(b.poses.back().x, kGoalC.x, 1e-9);
      EXPECT_NEAR(b.poses.back().y, kGoalC.y, 1e-9);
      for (size_t i = 1; i < b.poses.size(); ++i)  // no jumps: every step within a resample step (+ float)
        EXPECT_LE(std::hypot(b.poses[i].x - b.poses[i - 1].x, b.poses[i].y - b.poses[i - 1].y), 0.1 + 1e-6) << i;
    }
  }
  EXPECT_GE(short_before, 3);  // the scenario's starts: most end on a short segment without the final approach
}

// A path that already ends with a long enough segment is left as it is (bit for bit), and the staging pose's line is
// kept (hysteresis): from the staging pose itself the direct path is the straight line.
TEST(FinalApproach, LongFinalSegmentUnchanged) {
  const OccupancyGrid map = siteMap();
  HybridPlanner off(hunter(0.0), map), on(hunter(0.8), map);
  const Pose2D stage{kGoalC.x - 0.8 * std::cos(kGoalC.yaw), kGoalC.y - 0.8 * std::sin(kGoalC.yaw), kGoalC.yaw};
  for (const Pose2D& s : {stage, kStarts[1]}) {  // the staging pose; a near-goal start whose path ends with 0.93 m
    const HybridResult a = off.plan(s, kGoalC), b = on.plan(s, kGoalC);
    ASSERT_TRUE(a.ok && b.ok);
    EXPECT_FALSE(b.final_approach);
    ASSERT_EQ(a.poses.size(), b.poses.size());
    for (size_t i = 0; i < a.poses.size(); ++i) {
      EXPECT_EQ(a.poses[i].x, b.poses[i].x);
      EXPECT_EQ(a.poses[i].y, b.poses[i].y);
      EXPECT_EQ(a.poses[i].dir, b.poses[i].dir);
    }
  }
}

// The path JSON and plan_info carry "final_approach": true when it was used.
TEST(FinalApproach, PathAndPlanInfoFlag) {
  const OccupancyGrid map = siteMap();
  HybridPlanner planner(hunter(0.8), map);
  HybridCore core(planner, 0.0, 1.0);
  core.onPose(0.0, kStarts[0]);
  core.onGoal(0.0, "C", kGoalC.x, kGoalC.y, kGoalC.yaw);
  const auto out = core.tick(0.1);
  ASSERT_TRUE(out.has_value());
  const auto j = nlohmann::json::parse(*out);
  EXPECT_TRUE(j.value("final_approach", false));
  EXPECT_TRUE(planInfo(j).value("final_approach", false));
  EXPECT_NE(describePlan(j, 1.0, 1).find("final approach"), std::string::npos);
}
