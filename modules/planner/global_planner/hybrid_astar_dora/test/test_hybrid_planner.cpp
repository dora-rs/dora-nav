// HybridPlanner (Hybrid-A* on a nav_costmap::Costmap2D), HybridCore (when to plan, path JSON) and HybridConfig, on an
// in-memory box: inner free area x in [0, 4.6], y in [0, 3.2] (the frame of the synthetic site sim_box_3p2x4p6),
// walls 0.10 m thick, 0.25 m of unknown outside them, 0.05 m cells. A 0.82 x 0.64 m test outline around the rear
// axle, R 1.9 m.
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <optional>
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
const double kPi = 3.14159265358979323846;
const double kR = 1.9;
const Pose2D kStart{1.0, 1.6, 0.0};

// Inner free x in [0, 4.6], y in [0, 3.2]; occupied walls 0.10 m thick around it; unknown 0.25 m band outside them.
// extra_wall_x > 0: an occupied wall across the whole inside from x = extra_wall_x to extra_wall_x + 0.10.
OccupancyGrid box(double extra_wall_x = -1) {
  OccupancyGrid g;
  g.resolution = 0.05; g.origin_x = -0.35; g.origin_y = -0.35; g.width = 106; g.height = 78;
  g.data.assign(static_cast<size_t>(g.width) * g.height, -1);
  for (int j = 0; j < g.height; ++j)
    for (int i = 0; i < g.width; ++i) {
      const double x = g.origin_x + (i + 0.5) * g.resolution, y = g.origin_y + (j + 0.5) * g.resolution;
      const bool inner = x > 0 && x < 4.6 && y > 0 && y < 3.2;
      const bool walled = x > -0.10 && x < 4.70 && y > -0.10 && y < 3.30;
      const bool extra = extra_wall_x > 0 && x > extra_wall_x && x < extra_wall_x + 0.10;
      g.at(i, j) = inner && !extra ? 0 : walled ? 100 : -1;
    }
  return g;
}

HybridConfig testCar() {
  HybridConfig c;
  c.footprint = {{0.67, 0.32}, {0.67, -0.32}, {-0.15, -0.32}, {-0.15, 0.32}};
  c.minimum_turning_radius = kR;
  c.inflation_radius = 0.35;
  return c;
}

// The test outline grown by 0.15 m, as tools/profile renders the planning footprint (stop zone 0.10 + 0.05):
// inscribed radius 0.30 m (the rear edge), circumscribed 0.945 m.
HybridConfig grownCar() {
  HybridConfig c = testCar();
  c.footprint = {{0.82, 0.47}, {0.82, -0.47}, {-0.30, -0.47}, {-0.30, 0.47}};
  return c;
}

// box() with cell (i, j) set to v (0 free, 100 occupied, -1 unknown). kStart (1.0, 1.6) is in cell (27, 39).
OccupancyGrid boxWithCell(int i, int j, int8_t v) {
  OccupancyGrid g = box();
  g.at(i, j) = v;
  return g;
}

double angDiff(double a, double b) { return std::remainder(a - b, 2 * kPi); }

int dirChanges(const HybridResult& r) {
  int n = 0;
  for (size_t i = 1; i < r.poses.size(); ++i) n += r.poses[i].dir != r.poses[i - 1].dir;
  return n;
}

// Checks every path the planner returns: starts at the start, ends within the goal tolerance, dir +-1, steps of at
// most resample_m. Prints the numbers the plan's later tasks look at.
void checkPath(const char* name, const HybridResult& r, const Pose2D& start, const Pose2D& goal) {
  ASSERT_TRUE(r.ok) << name << ": " << r.reason;
  ASSERT_GE(r.poses.size(), 2u) << name;
  EXPECT_NEAR(r.poses.front().x, start.x, 1e-6) << name;
  EXPECT_NEAR(r.poses.front().y, start.y, 1e-6) << name;
  EXPECT_NEAR(angDiff(r.poses.front().yaw, start.yaw), 0.0, 1e-6) << name;
  EXPECT_LE(std::hypot(r.poses.back().x - goal.x, r.poses.back().y - goal.y), 0.10) << name;
  EXPECT_LE(std::fabs(angDiff(r.poses.back().yaw, goal.yaw)), 0.10) << name;
  for (size_t i = 0; i < r.poses.size(); ++i) {
    EXPECT_TRUE(r.poses[i].dir == 1 || r.poses[i].dir == -1) << name << " pose " << i;
    if (i > 0) {
      EXPECT_LE(std::hypot(r.poses[i].x - r.poses[i - 1].x, r.poses[i].y - r.poses[i - 1].y), 0.10 + 1e-6)
          << name << " pose " << i;
    }
  }
  std::printf("  %-8s %3zu poses, %d dir changes, %6d iterations, %7.1f ms\n", name, r.poses.size(), dirChanges(r),
              r.iterations, r.time_s * 1e3);
}

const Pose2D kStraight{2.0, 1.6, 0.0}, kLateral{2.5, 2.1, 0.0}, kTurn90{2.3, 1.6, kPi / 2}, kUTurn{1.0, 1.6, kPi};

// The footprint at q lies in the box's free area. The footprint is convex and the area an axis-aligned rectangle of
// free cells, so its vertices decide.
bool footprintInBox(const PathPose& q) {
  for (const auto& v : testCar().footprint) {
    const double x = q.x + v[0] * std::cos(q.yaw) - v[1] * std::sin(q.yaw);
    const double y = q.y + v[0] * std::sin(q.yaw) + v[1] * std::cos(q.yaw);
    if (!(x > 0 && x < 4.6 && y > 0 && y < 3.2)) return false;
  }
  return true;
}
}  // namespace

TEST(HybridPlanner, StraightInBox) {
  HybridPlanner p(testCar(), box());
  const auto r = p.plan(kStart, kStraight);
  ASSERT_NO_FATAL_FAILURE(checkPath("straight", r, kStart, kStraight));
  EXPECT_EQ(dirChanges(r), 0);
  EXPECT_EQ(r.poses.front().dir, 1);
}

TEST(HybridPlanner, LateralInBox) {
  HybridPlanner p(testCar(), box());
  ASSERT_NO_FATAL_FAILURE(checkPath("lateral", p.plan(kStart, kLateral), kStart, kLateral));
}

TEST(HybridPlanner, Turn90InBox) {
  HybridPlanner p(testCar(), box());
  const auto r = p.plan(kStart, kTurn90);
  ASSERT_NO_FATAL_FAILURE(checkPath("turn90", r, kStart, kTurn90));
  int reverse = 0;
  for (const auto& q : r.poses) reverse += q.dir == -1;
  EXPECT_GE(reverse, 1);
}

TEST(HybridPlanner, UTurnInBox) {  // Review Focus 2: same place, facing back -> a multi-point turn, not a degenerate path
  HybridPlanner p(testCar(), box());
  const auto r = p.plan(kStart, kUTurn);
  ASSERT_NO_FATAL_FAILURE(checkPath("uturn", r, kStart, kUTurn));
  EXPECT_GE(dirChanges(r), 2);
  EXPECT_GE(r.poses.size(), 10u);
}

TEST(HybridPlanner, CurvatureBounded) {  // consecutive poses of one direction turn no tighter than R (+ 0.05 1/m)
  auto cfg = testCar();
  cfg.turning_radius_margin = 0;  // this test states the brief's R 1.9 itself
  HybridPlanner p(cfg, box());
  for (const Pose2D& g : {kStraight, kLateral, kTurn90, kUTurn}) {
    const auto r = p.plan(kStart, g);
    ASSERT_TRUE(r.ok) << r.reason;
    for (size_t i = 1; i < r.poses.size(); ++i) {
      const auto &a = r.poses[i - 1], &b = r.poses[i];
      if (a.dir != b.dir) continue;
      const double ds = std::hypot(b.x - a.x, b.y - a.y);
      ASSERT_GT(ds, 1e-9) << "duplicate pose " << i << " for goal (" << g.x << ", " << g.y << ", " << g.yaw << ")";
      EXPECT_LE(std::fabs(angDiff(b.yaw, a.yaw)) / ds, 1 / kR + 0.05)
          << "pose " << i << " for goal (" << g.x << ", " << g.y << ", " << g.yaw << ")";
    }
  }
}

TEST(HybridPlanner, PlansWithMarginRadius) {  // R 1.9 + margin 0.2: no same-direction pair turns tighter than 1/2.1
  auto cfg = testCar();
  cfg.turning_radius_margin = 0.2;
  HybridPlanner p(cfg, box());
  const auto r = p.plan(kStart, kTurn90);
  ASSERT_TRUE(r.ok) << r.reason;
  for (size_t i = 1; i < r.poses.size(); ++i) {
    const auto &a = r.poses[i - 1], &b = r.poses[i];
    if (a.dir != b.dir) continue;
    const double ds = std::hypot(b.x - a.x, b.y - a.y);
    ASSERT_GT(ds, 1e-9) << "duplicate pose " << i;
    EXPECT_LE(std::fabs(angDiff(b.yaw, a.yaw)) / ds, 1 / 2.1 + 0.05) << "pose " << i;
  }
}

TEST(HybridPlanner, CuspPosesKept) {  // every cusp of the search's path (resample_m 0) is a pose of the resampled path
  auto raw_cfg = testCar();
  raw_cfg.resample_m = 0;
  const auto raw = HybridPlanner(raw_cfg, box()).plan(kStart, kTurn90);
  const auto out = HybridPlanner(testCar(), box()).plan(kStart, kTurn90);
  ASSERT_TRUE(raw.ok) << raw.reason;
  ASSERT_TRUE(out.ok) << out.reason;
  int cusps = 0;
  for (size_t i = 0; i + 1 < raw.poses.size(); ++i) {
    if (raw.poses[i].dir == raw.poses[i + 1].dir) continue;
    ++cusps;
    bool found = false;
    for (size_t k = 0; k + 1 < out.poses.size() && !found; ++k)
      found = std::hypot(out.poses[k].x - raw.poses[i].x, out.poses[k].y - raw.poses[i].y) < 1e-9 &&
              out.poses[k].dir == raw.poses[i].dir && out.poses[k + 1].dir != out.poses[k].dir;
    EXPECT_TRUE(found) << "cusp (" << raw.poses[i].x << ", " << raw.poses[i].y << ") missing";
  }
  EXPECT_GE(cusps, 1);
  EXPECT_EQ(dirChanges(out), cusps);
}

TEST(HybridPlanner, GoalInWallIsBlocked) {
  HybridPlanner p(testCar(), box());
  const auto r = p.plan(kStart, {0.0, 1.6, 0.0});
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.reason == "goal_blocked" || r.reason == "goal_off_map") << r.reason;
}

TEST(HybridPlanner, StartInLethal) {  // the rear of the footprint is in the wall
  HybridPlanner p(testCar(), box());
  const auto r = p.plan({0.02, 1.6, 0.0}, kStraight);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.reason, "start_in_lethal");
}

TEST(HybridPlanner, SearchLimitIsAnError) {  // Review Focus 1
  auto c = testCar();
  c.max_iterations = 10;
  HybridPlanner p(c, box());
  HybridResult r;
  EXPECT_NO_THROW(r = p.plan(kStart, kUTurn));
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.reason, "search_limit");
  EXPECT_TRUE(r.poses.empty());
}

// --- beyond the plan's list: the other failure reasons and the planner's own short paths ---

TEST(HybridPlanner, SearchTimeLimitIsAnError) {  // the deadline is checked before the first expansion
  auto c = testCar();
  c.max_planning_time_s = 1e-9;
  HybridPlanner p(c, box());
  HybridResult r;
  EXPECT_NO_THROW(r = p.plan(kStart, kUTurn));
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.reason, "search_limit");
}

TEST(HybridPlanner, NoPathIsAnError) {  // a wall across the box between start and goal: the search runs out of nodes
  auto c = testCar();
  c.max_planning_time_s = 30;  // ~1 s here (about 56k expansions): a busy machine must not make it a search_limit
  HybridPlanner p(c, box(1.8));
  const auto r = p.plan(kStart, {3.0, 1.6, 0.0});
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.reason, "no_path");
  EXPECT_LT(r.iterations, c.max_iterations);
}

TEST(HybridPlanner, OffMapIsAnError) {
  HybridPlanner p(testCar(), box());
  EXPECT_EQ(p.plan({-1.0, 1.6, 0.0}, kStraight).reason, "start_off_map");
  EXPECT_EQ(p.plan(kStart, {10.0, 1.6, 0.0}).reason, "goal_off_map");
}

TEST(HybridPlanner, GoalWithinToleranceIsOnePose) {
  HybridPlanner p(testCar(), box());
  const Pose2D g{1.05, 1.62, 0.05};
  const auto r = p.plan(kStart, g);
  ASSERT_TRUE(r.ok) << r.reason;
  ASSERT_EQ(r.poses.size(), 1u);
  EXPECT_DOUBLE_EQ(r.poses[0].x, g.x); EXPECT_DOUBLE_EQ(r.poses[0].y, g.y); EXPECT_DOUBLE_EQ(r.poses[0].yaw, g.yaw);
  EXPECT_EQ(r.poses[0].dir, 1);
}

TEST(HybridPlanner, GoalOneStepAwayIsReedsShepp) {  // 0.12 m ahead: beyond the tolerance; its node is 0.10 m ahead
  HybridPlanner p(testCar(), box());
  const Pose2D g{1.12, 1.6, 0.0};
  const auto r = p.plan(kStart, g);
  ASSERT_TRUE(r.ok) << r.reason;
  ASSERT_GE(r.poses.size(), 2u);
  EXPECT_DOUBLE_EQ(r.poses.front().x, kStart.x);
  EXPECT_NEAR(r.poses.back().x, 1.10, 1e-9); EXPECT_NEAR(r.poses.back().y, g.y, 1e-9);  // the goal's cell corner
  for (const auto& q : r.poses) EXPECT_EQ(q.dir, 1);
  EXPECT_EQ(r.iterations, 0);
}

// The one-step path near a wall (review of Task 3): the path goes to the goal's node (the nearest lattice point, here
// 0.10 m ahead on the start's row), not to the goal 0.024 m to the side of it, and every pose of it is checked.
TEST(HybridPlanner, ShortPathNearWallIsCollisionFree) {
  auto cfg = testCar();
  cfg.turning_radius_margin = 0;  // the one-step curve's length is that of R 1.9 (a larger R makes it longer)
  HybridPlanner p(cfg, box());
  const Pose2D start{1.000, 2.798, 0.0}, goal{1.080, 2.822, 0.0};
  const auto r = p.plan(start, goal);
  ASSERT_TRUE(r.ok) << r.reason;
  double len = 0;
  for (size_t i = 0; i < r.poses.size(); ++i) {
    EXPECT_TRUE(footprintInBox(r.poses[i])) << "pose " << i << " (" << r.poses[i].x << ", " << r.poses[i].y << ")";
    if (i > 0) len += std::hypot(r.poses[i].x - r.poses[i - 1].x, r.poses[i].y - r.poses[i - 1].y);
  }
  EXPECT_LE(std::hypot(r.poses.back().x - goal.x, r.poses.back().y - goal.y), 0.10);
  EXPECT_LT(len, 2 * std::sqrt(2.0) * 0.05);
}

// The paths the planner builds itself near the top wall: starts 1-2 mm off a cell row (as a robot stopped near its
// goal is), goals across the goal node's cell. Every pose of a one-step path (to the node) or a one-pose path (start
// within tolerance) is collision-free. max_iterations 1 keeps the sweep fast; the core's paths are not checked here.
TEST(HybridPlanner, ShortPathsNearWallAreCollisionFree) {
  auto c = testCar();
  c.max_iterations = 1;
  HybridPlanner p(c, box());
  int one_step = 0, one_pose = 0;
  for (const double sy : {2.798, 2.799, 2.801})
    for (int ix = -14; ix <= 14; ++ix)
      for (int iy = 0; iy < 8; ++iy)
        for (const double yaw : {0.0, 0.04, 0.08}) {
          const Pose2D start{1.0, sy, 0.0}, goal{1.0 + 0.01 * ix, 2.80 + 0.007 * iy, yaw};
          const auto r = p.plan(start, goal);
          const bool own = r.ok && (r.iterations == 0);
          if (!own) continue;
          (r.poses.size() == 1 ? one_pose : one_step)++;
          for (const auto& q : r.poses)
            ASSERT_TRUE(footprintInBox(q)) << "start y " << sy << ", goal (" << goal.x << ", " << goal.y << ", "
                                           << goal.yaw << "): pose (" << q.x << ", " << q.y << ", " << q.yaw << ")";
        }
  std::printf("  %d one-step and %d one-pose paths near the wall\n", one_step, one_pose);
  EXPECT_GT(one_step, 100);
  EXPECT_GT(one_pose, 100);
}

TEST(HybridPlanner, GoalWithinToleranceInWallIsBlocked) {  // the robot is near its goal, but the goal is in the wall
  HybridPlanner p(testCar(), box());
  const Pose2D start{1.0, 2.86, 0.0}, goal{1.0, 2.90, 0.0};  // footprint top edge 3.18 / 3.22; the wall is at 3.2
  ASSERT_TRUE(footprintInBox({start.x, start.y, start.yaw, 1}));
  const auto r = p.plan(start, goal);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.reason, "goal_blocked");
}

TEST(HybridPlanner, StartOffTheLatticeIsFollowedExactly) {  // the search starts at the pose, not at its cell / bin
  HybridPlanner p(testCar(), box());
  const Pose2D start{1.03, 1.62, 0.02};
  const auto r = p.plan(start, kStraight);
  ASSERT_NO_FATAL_FAILURE(checkPath("offgrid", r, start, kStraight));
  for (size_t i = 1; i < r.poses.size(); ++i) {
    const auto &a = r.poses[i - 1], &b = r.poses[i];
    EXPECT_EQ(b.dir, 1) << "pose " << i;
    EXPECT_LE(std::fabs(angDiff(b.yaw, a.yaw)) / std::hypot(b.x - a.x, b.y - a.y), 1 / kR + 0.05) << "pose " << i;
  }
}

TEST(HybridPlanner, NoReverseWhenNotAllowed) {
  auto c = testCar();
  c.allow_reverse = false;
  HybridPlanner p(c, box());
  const auto straight = p.plan(kStart, kStraight);
  ASSERT_TRUE(straight.ok) << straight.reason;
  for (const auto& q : straight.poses) EXPECT_EQ(q.dir, 1);
  const auto turn = p.plan(kStart, kTurn90);  // needs a reverse move in this box
  EXPECT_FALSE(turn.ok);
  EXPECT_EQ(turn.reason, "no_path");
}

// Review Focus 1 and 2: a goal in the start's own cell, turned by pi, when that cell does not expand in the core's
// wavefront (cost >= INSCRIBED). The upstream wavefront loop then popped an empty queue (a segfault in plan()).
// plan() returns normally: a path or an error reason.
TEST(HybridPlanner, UTurnOnUnknownStartCellReturns) {  // one unknown cell under the rear axle
  HybridPlanner p(grownCar(), boxWithCell(27, 39, -1));
  const auto r = p.plan(kStart, kUTurn);
  EXPECT_TRUE(r.ok || !r.reason.empty());
}

TEST(HybridPlanner, UTurnNearLethalCellBehindStartReturns) {  // one lethal cell 0.25 m behind the rear axle
  HybridPlanner p(grownCar(), boxWithCell(22, 39, 100));      // within the inscribed radius 0.30 m: start cell 253
  const auto r = p.plan(kStart, kUTurn);
  EXPECT_TRUE(r.ok || !r.reason.empty());
}

TEST(HybridPlanner, UTurnOnUnknownStartCellTraversingUnknownReturns) {  // unknown_is_lethal false: the start is valid
  auto c = grownCar();
  c.unknown_is_lethal = false;
  HybridPlanner p(c, boxWithCell(27, 39, -1));
  const auto r = p.plan(kStart, kUTurn);
  EXPECT_TRUE(r.ok) << r.reason;
}

namespace {
// (px, py) inside the footprint fp at pose q (even-odd rule)
bool insideFootprint(const std::vector<std::array<double, 2>>& fp, const PathPose& q, double px, double py) {
  const double c = std::cos(q.yaw), s = std::sin(q.yaw);
  const double lx = (px - q.x) * c + (py - q.y) * s, ly = -(px - q.x) * s + (py - q.y) * c;
  bool in = false;
  for (size_t i = 0, j = fp.size() - 1; i < fp.size(); j = i++)
    if ((fp[i][1] > ly) != (fp[j][1] > ly) &&
        lx < fp[j][0] + (ly - fp[j][1]) * (fp[i][0] - fp[j][0]) / (fp[i][1] - fp[j][1]))
      in = !in;
  return in;
}
}  // namespace

// Obstacles thinner than a motion primitive on the straight line from the start to (3.6, 1.6, 0), with the planning
// footprint as rendered (grown): no pose of the path has an obstacle cell inside the footprint, or the plan is an
// error. The collision check used to cover the outline only, so the path went straight through each of them.
TEST(HybridPlanner, SmallObstacleIsNeverInsideTheFootprint) {
  struct Obstacle { const char* name; int i0, i1, j0, j1; };  // cells, inclusive; x 2.30 m is column 53, y 1.6 row 39
  const HybridConfig cfg = grownCar();
  const Pose2D goal{3.6, 1.6, 0.0};
  for (const Obstacle& o : {Obstacle{"1 cell", 53, 53, 39, 39}, Obstacle{"0.05 x 0.30 m", 53, 53, 36, 41},
                            Obstacle{"0.10 x 0.30 m", 53, 54, 36, 41}}) {
    OccupancyGrid g = box();
    for (int i = o.i0; i <= o.i1; ++i)
      for (int j = o.j0; j <= o.j1; ++j) g.at(i, j) = 100;
    HybridPlanner p(cfg, g);
    const auto r = p.plan(kStart, goal);
    std::printf("  %-14s ok=%d %s, %zu poses, %d dir changes, %d iterations, %.1f ms\n", o.name, r.ok,
                r.reason.c_str(), r.poses.size(), dirChanges(r), r.iterations, r.time_s * 1e3);
    if (!r.ok) continue;
    for (size_t k = 0; k < r.poses.size(); ++k)
      for (int i = o.i0; i <= o.i1; ++i)
        for (int j = o.j0; j <= o.j1; ++j) {
          const double cx = g.origin_x + (i + 0.5) * g.resolution, cy = g.origin_y + (j + 0.5) * g.resolution;
          EXPECT_FALSE(insideFootprint(cfg.footprint, r.poses[k], cx, cy))
              << o.name << ": cell (" << i << ", " << j << ") inside the footprint at pose " << k << " ("
              << r.poses[k].x << ", " << r.poses[k].y << ", " << r.poses[k].yaw << ")";
        }
  }
}

// The adapter's own checks see an obstacle inside the footprint as well: at the start, at the goal.
TEST(HybridPlanner, ObstacleInsideFootprintAtStartOrGoal) {
  // cell (32, 39): 0.25 m ahead of kStart's rear axle, inside the test outline and touching none of its edges
  HybridPlanner p(testCar(), boxWithCell(32, 39, 100));
  EXPECT_EQ(p.plan(kStart, kStraight).reason, "start_in_lethal");
  EXPECT_EQ(p.plan({2.5, 1.6, 0.0}, {1.0, 1.6, 0.0}).reason, "goal_blocked");
}

// The search ends at the lattice point nearest the goal (cell corner, heading bin), not at the floor of its cell / bin.
TEST(HybridPlanner, GoalNodeIsNearestLatticePoint) {
  HybridPlanner p(testCar(), box());
  const double res = 0.05, bin = 2 * kPi / testCar().angle_bins;
  const Pose2D g{2.0 + 0.8 * res, 1.6 + 0.8 * res, 0.8 * bin};
  const auto r = p.plan(kStart, g);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_LE(std::hypot(r.poses.back().x - g.x, r.poses.back().y - g.y), 0.5 * res * std::sqrt(2.0) + 1e-6);
  EXPECT_LE(std::fabs(angDiff(r.poses.back().yaw, g.yaw)), kPi / testCar().angle_bins + 1e-6);
}

// The goal in the last column and row, past the half cell (rounding up would leave the map), at a heading that rounds
// up to bin 0 from the last bin: the node is clamped to the last cell and the path ends on the map. An all-free map
// and a 2 cm square outline, so that the cell is free and the outline fits in it (the box() map has no free cell there).
TEST(HybridPlanner, GoalInLastCellRoundsOnMap) {
  OccupancyGrid g;
  g.resolution = 0.05; g.origin_x = 0; g.origin_y = 0; g.width = 60; g.height = 50;
  g.data.assign(static_cast<size_t>(g.width) * g.height, 0);
  auto cfg = testCar();
  cfg.footprint = {{0.01, 0.01}, {0.01, -0.01}, {-0.01, -0.01}, {-0.01, 0.01}};
  HybridPlanner p(cfg, g);
  const double bin = 2 * kPi / cfg.angle_bins;
  const Pose2D start{1.0, 1.0, 0.0}, goal{(g.width - 0.45) * g.resolution, (g.height - 0.45) * g.resolution, 2 * kPi - 0.2 * bin};
  const auto r = p.plan(start, goal);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_NEAR(r.poses.back().x, (g.width - 1) * g.resolution, 1e-6);
  EXPECT_NEAR(r.poses.back().y, (g.height - 1) * g.resolution, 1e-6);
  EXPECT_NEAR(angDiff(r.poses.back().yaw, 0.0), 0.0, 1e-6);
}

TEST(HybridCore, DescribePlanCountsCusps) {
  nlohmann::json j = {{"goal_id", "g1"}, {"error", false}, {"poses", nlohmann::json::array()}};
  for (int d : {1, 1, -1, -1, 1}) j["poses"].push_back({{"x", 0.0}, {"y", 0.0}, {"yaw", 0.0}, {"dir", d}});
  EXPECT_EQ(describePlan(j, 12.5, 340), "plan for g1: ok, 5 poses, 2 cusps, 12.5 ms, 340 iterations");
}

TEST(HybridCore, DescribePlanError) {
  const nlohmann::json j = {{"goal_id", "g1"}, {"error", true}, {"reason", "no_path"}, {"poses", nlohmann::json::array()}};
  EXPECT_EQ(describePlan(j, 3.0, 10), "plan for g1: no_path, 3.0 ms, 10 iterations");
}

// --- HybridCore ---

TEST(HybridCore, PathJsonHasYawAndDir) {
  HybridPlanner p(testCar(), box());
  HybridCore c(p, 0.0);
  c.onPose(0.0, kStart);
  c.onGoal(0.0, "g1", kTurn90.x, kTurn90.y, kTurn90.yaw);
  const auto out = c.tick(0.0);
  ASSERT_TRUE(out);
  const auto j = nlohmann::json::parse(*out);
  EXPECT_FALSE(j["error"].get<bool>()) << j.value("reason", "");
  EXPECT_EQ(j["goal_id"], "g1");
  EXPECT_EQ(j["header"]["frame_id"], "map");
  EXPECT_EQ(j["header"]["seq"], 1);
  ASSERT_GT(j["poses"].size(), 2u);
  int reverse = 0;
  for (const auto& q : j["poses"]) {
    ASSERT_TRUE(q["x"].is_number() && q["y"].is_number() && q["yaw"].is_number()) << q.dump();
    const int d = q["dir"].get<int>();
    EXPECT_TRUE(d == 1 || d == -1) << q.dump();
    reverse += d == -1;
  }
  EXPECT_GE(reverse, 1);
  EXPECT_NEAR(angDiff(j["poses"].back()["yaw"].get<double>(), kTurn90.yaw), 0.0, 0.10);
  EXPECT_FALSE(c.tick(1.0));  // replan_period_s 0: once per goal
}

TEST(HybridCore, GoalWithoutYawFacesAway) {
  HybridPlanner p(testCar(), box());
  HybridCore c(p, 0.0);
  c.onPose(0.0, kStart);
  c.onGoal(0.0, "g2", 2.6, 2.2, std::nullopt);
  const auto out = c.tick(0.0);
  ASSERT_TRUE(out);
  const auto j = nlohmann::json::parse(*out);
  ASSERT_FALSE(j["error"].get<bool>()) << j.value("reason", "");
  EXPECT_NEAR(angDiff(j["poses"].back()["yaw"].get<double>(), std::atan2(2.2 - 1.6, 2.6 - 1.0)), 0.0, 0.1);
}

// A goal without a yaw within goal_tolerance_xy of the robot keeps the robot's heading: the direction of a few
// centimetres (here atan2(0.01, 0.03) = 0.32 rad) is noise, and outside goal_tolerance_yaw it would ask for a turn.
TEST(HybridCore, GoalWithoutYawAtTheRobotKeepsItsHeading) {
  HybridPlanner p(testCar(), box());
  HybridCore c(p, 0.0);
  const Pose2D robot{1.0, 1.6, 0.05};
  c.onPose(0.0, robot);
  c.onGoal(0.0, "g3", 1.03, 1.61, std::nullopt);
  const auto out = c.tick(0.0);
  ASSERT_TRUE(out);
  const auto j = nlohmann::json::parse(*out);
  ASSERT_FALSE(j["error"].get<bool>()) << j.value("reason", "");
  ASSERT_EQ(j["poses"].size(), 1u);  // already there: the one-pose path
  EXPECT_NEAR(j["poses"].back()["yaw"].get<double>(), robot.yaw, 1e-12);
}

TEST(HybridCore, ResendsSamePathWhenNotReplanning) {
  HybridPlanner p(testCar(), box());
  HybridCore c(p, 0.0, 1.0);
  c.onPose(0.0, kStart);
  c.onGoal(10.0, "g1", kTurn90.x, kTurn90.y, kTurn90.yaw);
  const auto first = c.tick(10.0);
  ASSERT_TRUE(first);
  EXPECT_FALSE(c.tick(10.5));
  const auto again = c.tick(11.0);
  ASSERT_TRUE(again);
  const auto a = nlohmann::json::parse(*first), b = nlohmann::json::parse(*again);
  EXPECT_EQ(b["goal_id"], "g1");
  EXPECT_FALSE(b["error"].get<bool>());
  EXPECT_EQ(a["poses"], b["poses"]);
  EXPECT_GT(b["header"]["timestamp"].get<double>(), a["header"]["timestamp"].get<double>());
  EXPECT_EQ(b["header"]["seq"].get<int>(), a["header"]["seq"].get<int>() + 1);
  EXPECT_FALSE(c.tick(11.5));
  EXPECT_TRUE(c.tick(12.0));
}

TEST(HybridCore, NoResendAfterErrorOrCancel) {
  {  // goal in the wall: an error path, never re-sent
    HybridPlanner p(testCar(), box());
    HybridCore c(p, 0.0, 1.0);
    c.onPose(0.0, kStart);
    c.onGoal(0.0, "bad", 4.65, 1.6, 0.0);
    const auto out = c.tick(0.0);
    ASSERT_TRUE(out);
    EXPECT_TRUE(nlohmann::json::parse(*out)["error"].get<bool>());
    EXPECT_FALSE(c.tick(1.0));
    EXPECT_FALSE(c.tick(5.0));
  }
  {  // cancel
    HybridPlanner p(testCar(), box());
    HybridCore c(p, 0.0, 1.0);
    c.onPose(0.0, kStart);
    c.onGoal(0.0, "g", kTurn90.x, kTurn90.y, kTurn90.yaw);
    ASSERT_TRUE(c.tick(0.0));
    c.onCancel(0.5);
    EXPECT_FALSE(c.tick(1.0));
    EXPECT_FALSE(c.tick(3.0));
  }
  {  // goal ended (another id's end does not stop it)
    HybridPlanner p(testCar(), box());
    HybridCore c(p, 0.0, 1.0);
    c.onPose(0.0, kStart);
    c.onGoal(0.0, "g", kTurn90.x, kTurn90.y, kTurn90.yaw);
    ASSERT_TRUE(c.tick(0.0));
    c.onGoalEnded(0.5, "other");
    EXPECT_TRUE(c.tick(1.0));
    c.onGoalEnded(1.5, "g");
    EXPECT_FALSE(c.tick(2.0));
    EXPECT_FALSE(c.tick(4.0));
  }
  {  // replanning: the replan_period_s path is unchanged (a fresh plan each period), resend_period_s is not extra
    HybridPlanner p(testCar(), box());
    HybridCore c(p, 3.0, 1.0);
    c.onPose(0.0, kStart);
    c.onGoal(0.0, "g", kTurn90.x, kTurn90.y, kTurn90.yaw);
    ASSERT_TRUE(c.tick(0.0));
    EXPECT_FALSE(c.tick(1.0));
    EXPECT_FALSE(c.tick(2.0));
    EXPECT_TRUE(c.tick(3.0));
  }
}

// The controller's replan request (at a cusp, or at the goal with the heading off): the next tick plans from the
// current pose although replan_period_s is 0, and the answer carries replan_seq; re-sends then carry the new path.
TEST(HybridCore, ReplanRequestPlansFromCurrentPose) {
  HybridPlanner p(testCar(), box());
  HybridCore c(p, 0.0, 1.0);
  c.onPose(0.0, kStart);
  c.onGoal(0.0, "g", kTurn90.x, kTurn90.y, kTurn90.yaw);
  const auto first = c.tick(0.0);
  ASSERT_TRUE(first);
  EXPECT_FALSE(nlohmann::json::parse(*first).contains("replan_seq"));
  const Pose2D moved{kStart.x + 0.3, kStart.y, kStart.yaw};
  c.onPose(0.2, moved);
  c.onReplan(0.3, "other", 7);  // another goal's request: ignored
  EXPECT_FALSE(c.tick(0.3));
  c.onReplan(0.4, "g", 7);
  const auto ans = c.tick(0.4);
  ASSERT_TRUE(ans);
  const auto a = nlohmann::json::parse(*ans);
  EXPECT_FALSE(a["error"].get<bool>()) << a.value("reason", "");
  EXPECT_EQ(a["replan_seq"].get<int>(), 7);
  EXPECT_NEAR(a["poses"][0]["x"].get<double>(), moved.x, 1e-9);  // planned from where the robot is now
  EXPECT_NEAR(a["poses"][0]["y"].get<double>(), moved.y, 1e-9);
  EXPECT_NE(describePlan(a, 1.0, 1).find("(replan 7)"), std::string::npos) << describePlan(a, 1.0, 1);
  EXPECT_FALSE(c.tick(0.5));  // answered once
  const auto again = c.tick(1.4);  // the re-send: the new path, no replan_seq
  ASSERT_TRUE(again);
  const auto b = nlohmann::json::parse(*again);
  EXPECT_EQ(b["poses"], a["poses"]);
  EXPECT_FALSE(b.contains("replan_seq"));
}

TEST(HybridCore, PlanInfoSummarisesPath) {
  const nlohmann::json m = {{"goal_id", "g"}, {"error", false}, {"replan_seq", 3},
                            {"poses", {{{"x", 0.0}, {"y", 0.0}, {"dir", 1}}, {{"x", 1.0}, {"y", 0.0}, {"dir", 1}},
                                       {{"x", 0.5}, {"y", 0.0}, {"dir", -1}}, {{"x", 0.5}, {"y", 0.5}, {"dir", 1}}}}};
  const auto j = planInfo(m);
  EXPECT_EQ(j["goal_id"], "g"); EXPECT_TRUE(j["ok"].get<bool>());
  EXPECT_EQ(j["poses"].get<int>(), 4); EXPECT_EQ(j["cusps"].get<int>(), 2);
  EXPECT_NEAR(j["length_m"].get<double>(), 2.0, 1e-9); EXPECT_EQ(j["replan_seq"].get<int>(), 3);
  const auto e = planInfo({{"goal_id", "g"}, {"error", true}, {"reason", "no_path"}, {"poses", nlohmann::json::array()}});
  EXPECT_FALSE(e["ok"].get<bool>()); EXPECT_EQ(e["reason"], "no_path"); EXPECT_EQ(e["cusps"].get<int>(), 0);
  EXPECT_FALSE(e.contains("replan_seq"));
}

TEST(HybridCore, FailedReplanKeepsLastPlan) {  // the robot's pose in the wall: an error answer, the old path re-sent
  HybridPlanner p(testCar(), box());
  HybridCore c(p, 0.0, 1.0);
  c.onPose(0.0, kStart);
  c.onGoal(0.0, "g", kTurn90.x, kTurn90.y, kTurn90.yaw);
  const auto first = c.tick(0.0);
  ASSERT_TRUE(first);
  c.onPose(0.2, Pose2D{4.65, 1.6, 0.0});
  c.onReplan(0.3, "g", 1);
  const auto ans = c.tick(0.3);
  ASSERT_TRUE(ans);
  const auto a = nlohmann::json::parse(*ans);
  EXPECT_TRUE(a["error"].get<bool>());
  EXPECT_EQ(a["replan_seq"].get<int>(), 1);
  const auto again = c.tick(1.3);
  ASSERT_TRUE(again);
  const auto b = nlohmann::json::parse(*again);
  EXPECT_FALSE(b["error"].get<bool>());
  EXPECT_EQ(b["poses"], nlohmann::json::parse(*first)["poses"]);
}

TEST(HybridCore, ReplanIgnoredBeforeFirstPlanOrAfterEnd) {
  HybridPlanner p(testCar(), box());
  HybridCore c(p, 0.0, 0.0);
  c.onGoal(0.0, "g", kTurn90.x, kTurn90.y, kTurn90.yaw);
  c.onReplan(0.0, "g", 1);  // no plan yet: the first plan is not an answer
  c.onPose(0.1, kStart);
  const auto first = c.tick(0.1);
  ASSERT_TRUE(first);
  EXPECT_FALSE(nlohmann::json::parse(*first).contains("replan_seq"));
  c.onGoalEnded(0.2, "g");
  c.onReplan(0.3, "g", 2);
  EXPECT_FALSE(c.tick(0.3));
}

// --- HybridConfig ---

namespace {
std::string writeConfig(const std::string& name, const nlohmann::json& j) {
  const std::string path = ::testing::TempDir() + name;
  std::ofstream(path) << j.dump();
  return path;
}
}  // namespace

TEST(HybridConfig, NeedsTurningRadius) {
  nlohmann::json j = {{"map_yaml", "map.yaml"},
                      {"footprint", {{0.67, 0.32}, {0.67, -0.32}, {-0.15, -0.32}, {-0.15, 0.32}}},
                      {"minimum_turning_radius", 0.0}};
  HybridConfig c; std::string err;
  EXPECT_FALSE(loadHybridConfig(writeConfig("hybrid_no_radius.json", j), c, err));
  EXPECT_NE(err.find("minimum_turning_radius"), std::string::npos) << err;
  // the module default is robot-neutral: the radius comes from the robot profile
  err.clear();
  EXPECT_FALSE(loadHybridConfig(std::string(HYBRID_ASTAR_DIR) + "/config/hybrid_astar_default.json", c, err));
  EXPECT_NE(err.find("minimum_turning_radius"), std::string::npos) << err;
  // with a radius: loads, and the keys it leaves out keep the plan's defaults
  j["minimum_turning_radius"] = 1.9;
  err.clear();
  ASSERT_TRUE(loadHybridConfig(writeConfig("hybrid_radius.json", j), c, err)) << err;
  EXPECT_DOUBLE_EQ(c.minimum_turning_radius, 1.9);
  EXPECT_EQ(c.footprint.size(), 4u);
  EXPECT_TRUE(c.allow_reverse); EXPECT_TRUE(c.unknown_is_lethal);
  EXPECT_DOUBLE_EQ(c.inflation_radius, 0.35); EXPECT_DOUBLE_EQ(c.goal_tolerance_xy, 0.10);
  EXPECT_EQ(c.angle_bins, 72); EXPECT_EQ(c.max_iterations, 200000); EXPECT_DOUBLE_EQ(c.max_planning_time_s, 2.0);
  EXPECT_DOUBLE_EQ(c.resample_m, 0.10);
}

TEST(HybridConfig, NeedsFootprint) {
  const nlohmann::json j = {{"map_yaml", "map.yaml"}, {"footprint", {{0.5, 0.3}, {0.5, -0.3}}},
                            {"minimum_turning_radius", 1.9}};
  HybridConfig c; std::string err;
  EXPECT_FALSE(loadHybridConfig(writeConfig("hybrid_two_vertices.json", j), c, err));
  EXPECT_NE(err.find("footprint"), std::string::npos) << err;
}

TEST(HybridConfig, TurningRadiusMarginDefaultsAndRejectsNegative) {
  nlohmann::json j = {{"map_yaml", "m.yaml"}, {"footprint", {{0.5, 0.3}, {0.5, -0.3}, {-0.2, 0.0}}},
                      {"minimum_turning_radius", 1.9}};
  HybridConfig c; std::string err;
  ASSERT_TRUE(loadHybridConfig(writeConfig("hybrid_margin_default.json", j), c, err)) << err;
  EXPECT_DOUBLE_EQ(c.turning_radius_margin, 0.2);
  EXPECT_DOUBLE_EQ(c.resend_period_s, 1.0);
  j["turning_radius_margin"] = -0.1;
  HybridConfig d;
  EXPECT_FALSE(loadHybridConfig(writeConfig("hybrid_margin_neg.json", j), d, err));
  EXPECT_NE(err.find("turning_radius_margin"), std::string::npos) << err;
  j["turning_radius_margin"] = 0.0; j["resend_period_s"] = -1.0;
  HybridConfig e;
  EXPECT_FALSE(loadHybridConfig(writeConfig("hybrid_resend_neg.json", j), e, err));
  EXPECT_NE(err.find("resend_period_s"), std::string::npos) << err;
}
TEST(HybridCore, EarlierGoalCancelCannotStopNewGoal) {
    HybridPlanner p(testCar(), box());
    HybridCore c(p, 0.0, 1.0);
    c.onPose(0.0, kStart);
    c.onGoal(0.0, "g", kTurn90.x, kTurn90.y, kTurn90.yaw);
    ASSERT_TRUE(c.tick(0.0));
    EXPECT_FALSE(c.onCancel(0.5, "earlier"));
    EXPECT_TRUE(c.tick(1.0));
    EXPECT_TRUE(c.onCancel(1.5, "g"));
    EXPECT_FALSE(c.tick(2.0));
    EXPECT_FALSE(c.tick(4.0));
  }

namespace {
nlohmann::json executionMeta(const std::string& id) {
  return {{"robot_id","r1"},{"resource","base"},{"task_id","task-A"},{"backend_goal_id",id},
          {"backend_instance","nav-instance"},{"control_epoch","2"},{"boot_id","boot-A"},
          {"hard_deadline_ns","1000000000"},{"limits",{{"linear_speed_m_s",0.2},{"angular_speed_rad_s",0.3}}}};
}
}

TEST(HybridCore, ExecutionReplayRetainsPlanAndContext) {
  HybridPlanner p(testCar(), box()); HybridCore c(p,0.0,0.0);
  auto execution=executionMeta("dock-r2");
  c.onPose(0.0,kStart);
  ASSERT_TRUE(c.onGoal(0.0,"dock-r2",kTurn90.x,kTurn90.y,kTurn90.yaw,execution));
  auto path=c.tick(0.0); ASSERT_TRUE(path);
  EXPECT_EQ(nlohmann::json::parse(*path).at("execution"),execution);
  EXPECT_FALSE(c.onGoal(0.1,"dock-r2",kTurn90.x,kTurn90.y,kTurn90.yaw,execution));
  EXPECT_FALSE(c.tick(0.1));
  EXPECT_FALSE(c.onCancel(0.2,"dock",execution));
  EXPECT_TRUE(c.onCancel(0.3,"dock-r2",execution));
}

TEST(HybridCore, ExecutionCancelBeforeGoalPreventsDelayedAdmission) {
  HybridPlanner p(testCar(),box());HybridCore c(p,0.0,0.0);
  auto a=executionMeta("A");auto b=executionMeta("B");
  ASSERT_TRUE(c.onGoal(0,"B",kTurn90.x,kTurn90.y,kTurn90.yaw,b));
  EXPECT_FALSE(c.onCancel(0.1,"A",a));
  EXPECT_FALSE(c.onGoal(0.2,"A",kTurn90.x,kTurn90.y,kTurn90.yaw,a));
}
