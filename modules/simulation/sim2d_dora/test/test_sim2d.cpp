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

// Task 4 step 5: on the formal map (garage_20261121; skipped when this machine does not have it) the start and the
// inspection points are collision-free at any heading (the robot turns in place there) with no scan points in the stop
// zone.
TEST(SimGarage, InspectionPointsAreCollisionFree) {
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(std::string(SIM2D_DORA_DIR) + "/config/sim2d_garage.json", c, err)) << err;
  OccupancyGrid g;
  if (!nav_costmap::loadMapYaml(c.map_yaml, g, err)) GTEST_SKIP() << "formal map not on this machine: " << err;
  const nav_costmap::Footprint zone({{0.19, 0.30}, {0.19, -0.30}, {-0.41, -0.30}, {-0.41, 0.30}});
  struct P { const char* name; double x, y; };
  for (const P& p : {P{"P5/start", 0.0, 0.0}, P{"P", 0.0, 1.0}, P{"Q", 1.5, 1.5}, P{"R", 3.0, 0.5}}) {
    double worst = 1e9; int most = 0;
    for (int k = 0; k < 8; ++k) {
      SimConfig at = c; at.start = {p.x, p.y, k * M_PI / 4};
      Sim2D s(at, g);
      s.step(0.0);
      EXPECT_EQ(s.collisions(), 0) << p.name << " heading " << k * 45;
      worst = std::min(worst, s.clearance());
      most = std::max(most, nav_costmap::countInPolygon(s.scan(0.0), zone));
    }
    std::printf("  %-9s min clearance over 8 headings %.3f m, max scan points in the stop zone %d\n", p.name, worst, most);
    EXPECT_LE(most, 3) << p.name;  // Nav2 collision_monitor stops above max_points 3
  }
}

// Task 7: bicycle model for kinematics ackermann.
namespace {
SimConfig ackCfg() {
  SimConfig c = cfg();
  c.kinematics.type = "ackermann"; c.kinematics.wheelbase = 0.6; c.kinematics.max_steering_angle = std::atan(0.6 / 1.9);
  return c;
}
}  // namespace

TEST(Sim2D, AckermannSteerClamped) {  // w = 1.0 asks for more than the steering allows: w = v*tan(dmax)/L = 0.3/1.9
  Sim2D s(ackCfg(), freeMap());
  drive(s, 0.0, 1.0, 0.3, 1.0);
  EXPECT_NEAR(s.w(), 0.3 / 1.9, 1e-9);
  EXPECT_NEAR(s.pose().yaw, 0.3 / 1.9, 1e-6);
}

TEST(Sim2D, AckermannNoTurnInPlace) {  // Review Focus 5
  Sim2D s(ackCfg(), freeMap());
  drive(s, 0.0, 1.0, 0.0, 0.6);
  EXPECT_EQ(s.w(), 0.0); EXPECT_EQ(s.v(), 0.0);
  EXPECT_EQ(s.pose().x, 0.0); EXPECT_EQ(s.pose().y, 0.0); EXPECT_EQ(s.pose().yaw, 0.0);
  EXPECT_FALSE(std::isnan(s.pose().x) || std::isnan(s.pose().y) || std::isnan(s.pose().yaw) || std::isnan(s.w()));
}

TEST(Sim2D, AckermannReverseArc) {  // v<0, w<0: steering angle positive (w/v > 0), w_ = v*tan(d)/L keeps the sign of w
  Sim2D s(ackCfg(), freeMap());
  drive(s, 0.0, 1.0, -0.2, -0.05);
  EXPECT_LT(s.pose().x, -0.1);
  EXPECT_LT(s.pose().yaw, 0.0);
  EXPECT_NEAR(s.w(), -0.05, 1e-9);
}

TEST(SimConfig, LoadsKinematics) {
  const char* t = std::getenv("TMPDIR");
  const std::string path = std::string(t ? t : "/tmp") + "/sim2d_kin_test.json";
  FILE* f = std::fopen(path.c_str(), "w");
  std::fputs(R"({"map_yaml":"/x/map.yaml","footprint":[[0.1,0.1],[0.1,-0.1],[-0.1,-0.1],[-0.1,0.1]],
    "kinematics":{"type":"ackermann","wheelbase":0.6,"max_steering_angle":0.3}})", f);
  std::fclose(f);
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(path, c, err)) << err;
  EXPECT_EQ(c.kinematics.type, "ackermann");
  EXPECT_DOUBLE_EQ(c.kinematics.wheelbase, 0.6); EXPECT_DOUBLE_EQ(c.kinematics.max_steering_angle, 0.3);
}

TEST(SimConfig, BadKinematicsIsAnError) {
  const char* t = std::getenv("TMPDIR");
  const std::string path = std::string(t ? t : "/tmp") + "/sim2d_badkin_test.json";
  auto load = [&](const char* kin, std::string& err) {
    FILE* f = std::fopen(path.c_str(), "w");
    std::fputs((std::string(R"({"map_yaml":"/x/map.yaml","footprint":[[0.1,0.1],[0.1,-0.1],[-0.1,-0.1],[-0.1,0.1]],"kinematics":)") + kin + "}").c_str(), f);
    std::fclose(f);
    SimConfig c; return loadSimConfig(path, c, err);
  };
  std::string err;
  EXPECT_FALSE(load(R"({"type":"ackermann","wheelbase":0,"max_steering_angle":0.3})", err));
  EXPECT_NE(err.find("wheelbase"), std::string::npos) << err;
  EXPECT_FALSE(load(R"({"type":"ackermann","wheelbase":0.6,"max_steering_angle":1.6})", err));
  EXPECT_NE(err.find("max_steering_angle"), std::string::npos) << err;
  EXPECT_FALSE(load(R"({"type":"ackermann","wheelbase":0.6,"max_steering_angle":0})", err));
  EXPECT_NE(err.find("max_steering_angle"), std::string::npos) << err;
  EXPECT_FALSE(load(R"({"type":"tricycle"})", err));
  EXPECT_NE(err.find("type"), std::string::npos) << err;
}
