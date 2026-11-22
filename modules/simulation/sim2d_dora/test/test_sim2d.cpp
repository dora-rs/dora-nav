// Sim2D: unicycle kinematics, command timeout, grid ray-cast scan (binned like cloud_to_scan, base frame), collision
// counting against the world = map occupied cells - clear polygons + active boxes.
#include <cmath>

#include <gtest/gtest.h>

#include "sim2d.h"

using namespace sim2d_dora;
using nav_costmap::OccupancyGrid;

namespace {
// 6 m x 4 m free map, resolution 0.05, origin (-1, -2).
OccupancyGrid freeMap() {
  OccupancyGrid g; g.resolution = 0.05; g.origin_x = -1.0; g.origin_y = -2.0; g.width = 120; g.height = 80;
  g.data.assign(static_cast<size_t>(g.width) * g.height, 0);
  return g;
}
SimConfig cfg() {
  SimConfig c;
  c.footprint = {{0.09, 0.20}, {0.09, -0.20}, {-0.31, -0.20}, {-0.31, 0.20}};
  c.start = {0.0, 0.0, 0.0};
  return c;
}
void drive(Sim2D& s, double t0, double t1, double v, double w, bool command = true) {
  for (double t = t0; t <= t1 + 1e-9; t += 0.05) {
    if (command) s.setCmd(t, v, w);
    s.step(t);
  }
}
}  // namespace

TEST(Sim2D, UnicycleStraightAndTurn) {
  Sim2D s(cfg(), freeMap());
  drive(s, 0.0, 1.0, 0.2, 0.0);
  EXPECT_NEAR(s.pose().x, 0.2, 1e-6); EXPECT_NEAR(s.pose().y, 0.0, 1e-9);
  drive(s, 1.05, 2.0, 0.0, 0.6);
  EXPECT_NEAR(s.pose().yaw, 0.6, 1e-6); EXPECT_NEAR(s.pose().x, 0.2, 1e-6);
}

TEST(Sim2D, CmdTimeoutStops) {
  Sim2D s(cfg(), freeMap());
  s.setCmd(0.0, 0.2, 0.0);
  drive(s, 0.0, 2.0, 0, 0, false);
  EXPECT_NEAR(s.pose().x, 0.10, 0.011);  // moves 0.5 s, then the 0.5 s command timeout zeroes it
  EXPECT_EQ(s.v(), 0.0);
}

TEST(Sim2D, ScanSeesWall) {
  auto g = freeMap();
  for (int y = 0; y < g.height; ++y) g.at(40, y) = 100;  // wall cells span x = [1.0, 1.05)
  Sim2D s(cfg(), g);
  s.step(0.0);
  const auto sc = s.scan(0.0);
  const size_t ahead = static_cast<size_t>((0.0 - sc.angle_min) / sc.angle_increment);
  EXPECT_NEAR(sc.ranges[ahead], 1.0, 0.05);  // base_footprint frame (the sensor is 0.03 m ahead of it)
}

TEST(Sim2D, CollisionCounted) {
  SimConfig c = cfg(); c.boxes.push_back(Box{0.6, 0.0, 0.2, 0.4});
  Sim2D s(c, freeMap());
  drive(s, 0.0, 3.0, 0.2, 0.0);
  EXPECT_GT(s.collisions(), 0);
  EXPECT_EQ(s.minClearance(), 0.0);
}

TEST(Sim2D, ClearPolygonRemovesPoints) {
  auto g = freeMap(); g.at(19, 40) = 100;  // a cell under the robot at (-0.025, 0.025)
  Sim2D dirty(cfg(), g);
  dirty.step(0.0);
  EXPECT_GT(dirty.collisions(), 0);
  SimConfig c = cfg(); c.clear_polygons.push_back({{0.2, 0.3}, {0.2, -0.3}, {-0.4, -0.3}, {-0.4, 0.3}});
  Sim2D clean(c, g);
  clean.step(0.0);
  EXPECT_EQ(clean.collisions(), 0);
  EXPECT_GT(clean.minClearance(), 0.0);
}

TEST(Sim2D, ClearPolygonRemovesOverlappingCells) {  // a cell whose centre is just outside but whose square overlaps
  auto g = freeMap(); g.at(25, 40) = 100;  // centre x = 0.275, spans [0.25, 0.30)
  SimConfig c = cfg(); c.clear_polygons.push_back({{0.26, 0.1}, {0.26, -0.1}, {0.0, -0.1}, {0.0, 0.1}});
  Sim2D s(c, g);
  s.step(0.0);
  EXPECT_GE(s.clearance(), 1.0 - 1e-9);  // nothing left within the 1 m window
}

TEST(Sim2D, ClearDiscRemovesCells) {
  auto g = freeMap(); g.at(28, 40) = 100; g.at(40, 40) = 100;  // centres at x = 0.425 and x = 1.025
  SimConfig c = cfg(); c.clear_discs.push_back({0.0, 0.0, 0.51});
  Sim2D s(c, g);
  s.step(0.0);
  EXPECT_NEAR(s.clearance(), 1.025 - 0.09, 1e-9);  // only the far cell remains
}

TEST(Sim2D, BoxActiveWindow) {
  SimConfig c = cfg(); c.boxes.push_back(Box{0.0, 0.0, 0.2, 0.2, 0.0, 1.0, 2.0});  // under the robot from 1 s to 2 s
  Sim2D s(c, freeMap());
  drive(s, 0.0, 0.9, 0, 0);
  EXPECT_EQ(s.collisions(), 0);
  drive(s, 1.0, 1.9, 0, 0);
  const int during = s.collisions();
  EXPECT_GT(during, 0);
  drive(s, 2.0, 3.0, 0, 0);
  EXPECT_EQ(s.collisions(), during);
}

TEST(Sim2D, BoxAppearsWhenRobotNear) {  // trigger_dist: the box shows up the first time the robot comes that close
  SimConfig c = cfg(); Box b; b.x = 1.0; b.y = 0.0; b.w = 0.2; b.h = 0.2; b.trigger_dist = 0.7; c.boxes.push_back(b);
  Sim2D s(c, freeMap());
  s.step(0.0);
  EXPECT_TRUE(std::isinf(s.scan(0.0).ranges[static_cast<size_t>(M_PI / 0.00873)]));  // not there yet (1.0 m away)
  drive(s, 0.05, 2.0, 0.2, 0.0);                                                          // now at x = 0.4: 0.6 m away
  const auto sc = s.scan(2.0);
  EXPECT_NEAR(sc.ranges[static_cast<size_t>(M_PI / 0.00873)], 0.9 - 0.4, 0.06);
  EXPECT_EQ(s.collisions(), 0);
}

TEST(SimConfig, LoadsPosePolygonsAndBoxes) {
  const char* t = std::getenv("TMPDIR");
  const std::string path = std::string(t ? t : "/tmp") + "/sim2d_cfg_test.json";
  FILE* f = std::fopen(path.c_str(), "w");
  std::fputs(R"({"map_yaml":"/x/map.yaml","start":[1,2,90],"footprint":[[0.1,0.1],[0.1,-0.1],[-0.1,-0.1],[-0.1,0.1]],
    "clear_polygons":[{"pose":[1,0,90],"polygon":[[1,0],[0,1],[-1,0]]}],
    "clear_discs":[{"x":1,"y":2,"r":0.5}],
    "boxes":[{"x":3,"y":4,"w":0.4,"h":0.2,"yaw_deg":0,"t_on":5,"trigger_dist":0.8}]})", f);
  std::fclose(f);
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(path, c, err)) << err;
  EXPECT_EQ(c.map_yaml, "/x/map.yaml");
  EXPECT_NEAR(c.start.yaw, M_PI / 2, 1e-12);
  ASSERT_EQ(c.clear_polygons.size(), 1u);
  EXPECT_NEAR(c.clear_polygons[0][0][0], 1.0, 1e-9); EXPECT_NEAR(c.clear_polygons[0][0][1], 1.0, 1e-9);  // (1,0) rotated 90 deg + (1,0)
  ASSERT_EQ(c.boxes.size(), 1u); EXPECT_DOUBLE_EQ(c.boxes[0].t_on, 5.0); EXPECT_GT(c.boxes[0].t_off, 1e17);
  EXPECT_DOUBLE_EQ(c.boxes[0].trigger_dist, 0.8);
  ASSERT_EQ(c.clear_discs.size(), 1u); EXPECT_DOUBLE_EQ(c.clear_discs[0][2], 0.5);
}

// Task 4 step 5: on the formal map (skipped when this machine does not have it) the ROS arrival poses, the start and the
// goals (at any heading: the robot turns in place there) are collision-free with < 3 scan points in the stop zone.
TEST(SimGarage, RosArrivalPosesAreCollisionFree) {
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(std::string(SIM2D_DORA_DIR) + "/config/sim2d_garage.json", c, err)) << err;
  OccupancyGrid g;
  if (!nav_costmap::loadMapYaml(c.map_yaml, g, err)) GTEST_SKIP() << "formal map not on this machine: " << err;
  const nav_costmap::Footprint zone({{0.19, 0.30}, {0.19, -0.30}, {-0.41, -0.30}, {-0.41, 0.30}});
  struct P { const char* name; double x, y, yaw_deg; bool must_be_free; };
  for (const P& p : {P{"start", 0.444, -0.928, 0, true}, P{"P ros", 0.464, 0.472, -0.2, true}, P{"Q ros", 1.932, 0.743, -0.8, true},
                     P{"P5 ros", 0.446, -0.903, 2.4, true}, P{"P goal", 0.44, 0.49, 0, true}, P{"Q goal", 1.93, 0.75, 0, true},
                     P{"P5 goal", 0.44, -0.93, 0, true}, P{"P5 goal 90", 0.44, -0.93, 90, true}, P{"P5 goal -135", 0.44, -0.93, -135, true}}) {
    SimConfig at = c; at.start = {p.x, p.y, p.yaw_deg * M_PI / 180};
    Sim2D s(at, g);
    s.step(0.0);
    const int in_zone = nav_costmap::countInPolygon(s.scan(0.0), zone);
    std::printf("  %-8s collisions %d  clearance %.3f m  scan points in stop zone %d\n", p.name, s.collisions(), s.clearance(), in_zone);
    if (p.must_be_free) { EXPECT_EQ(s.collisions(), 0) << p.name; EXPECT_LT(in_zone, 3) << p.name; }
  }
}
