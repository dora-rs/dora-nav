// Costmap2D: Nav2 cost values (0 free, 1..252 inflated, 253 inscribed, 254 lethal, 255 unknown) and the scan
// obstacle layer (mark the hit, clear the ray in front of it, never clear the static map).
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "costmap2d.h"

using namespace nav_costmap;

namespace {
// 4 m x 2 m free map, resolution 0.05, origin (0, 0); one lethal cell at (2.025, 1.025) (cell (40, 20)).
OccupancyGrid freeMap(int w = 80, int h = 40) {
  OccupancyGrid g; g.resolution = 0.05; g.origin_x = 0; g.origin_y = 0; g.width = w; g.height = h;
  g.data.assign(static_cast<size_t>(w) * h, 0);
  return g;
}
InflationParams tracer() { InflationParams p; p.inflation_radius = 0.55; p.cost_scaling = 3.0; p.inscribed_radius = 0.09; return p; }
LaserScan oneBeam(float range) {  // a single beam straight ahead (+x of the robot)
  LaserScan s; s.stamp = 0; s.angle_min = 0; s.angle_increment = 0.01f; s.range_min = 0.15f; s.range_max = 8.0f;
  s.ranges = {range};
  return s;
}
}  // namespace

TEST(Costmap, InflationValues) {
  auto g = freeMap(); g.at(40, 20) = 100;
  Costmap2D c(g, tracer());
  EXPECT_EQ(c.cost(40, 20), 254);
  EXPECT_EQ(c.cost(41, 20), 253);  // 0.05 m <= inscribed 0.09
  EXPECT_NEAR(c.cost(46, 20), 252.0 * std::exp(-3.0 * (0.30 - 0.09)), 1.0);  // 0.30 m
  EXPECT_EQ(c.cost(52, 20), 0);    // 0.60 m > inflation radius
}

TEST(Costmap, UnknownIs255) {
  auto g = freeMap(); g.at(10, 10) = -1;
  Costmap2D c(g, tracer());
  EXPECT_EQ(c.cost(10, 10), 255);
  EXPECT_EQ(c.cost(11, 10), 0);   // unknown does not inflate
}

TEST(Costmap, ScanMarksAndClears) {
  Costmap2D c(freeMap(), tracer());
  const Pose2D robot{0.5, 1.0, 0.0};
  c.updateObstacles(robot, oneBeam(1.0f), ObstacleParams{});
  int mx, my;
  ASSERT_TRUE(c.worldToMap(1.5, 1.0, mx, my));
  EXPECT_EQ(c.cost(mx, my), 254);
  c.updateObstacles(robot, oneBeam(2.0f), ObstacleParams{});  // something farther now: the old hit is cleared
  EXPECT_LT(c.cost(mx, my), 253);
  ASSERT_TRUE(c.worldToMap(2.5, 1.0, mx, my));
  EXPECT_EQ(c.cost(mx, my), 254);
}

TEST(Costmap, ObstacleBeyondMarkRangeOnlyClears) {
  Costmap2D c(freeMap(), tracer());
  const Pose2D robot{0.1, 1.0, 0.0};
  ObstacleParams op; op.obstacle_max_range = 3.5; op.raytrace_max_range = 4.0;
  c.updateObstacles(robot, oneBeam(3.7f), op);
  int mx, my;
  ASSERT_TRUE(c.worldToMap(3.8, 1.0, mx, my));
  EXPECT_LT(c.cost(mx, my), 253);
}

TEST(Costmap, ClearingDoesNotRemoveStatic) {
  auto g = freeMap(); g.at(30, 20) = 100;  // static wall cell at x = 1.525
  Costmap2D c(g, tracer());
  c.updateObstacles(Pose2D{0.5, 1.025, 0.0}, oneBeam(2.5f), ObstacleParams{});  // the ray passes through it
  EXPECT_EQ(c.cost(30, 20), 254);
}

TEST(Costmap, UnknownWithinInscribedOfLethalIsInscribed) {  // Nav2 InflationLayer: unknown takes >= 253 inflation
  auto g = freeMap(); g.at(40, 20) = 100; g.at(41, 20) = -1; g.at(45, 20) = -1;
  Costmap2D c(g, tracer());
  EXPECT_EQ(c.cost(41, 20), 253);
  EXPECT_EQ(c.cost(45, 20), 255);  // 0.25 m: inflated but below inscribed -> stays unknown
}
