// Sim2D: unicycle kinematics, command timeout, grid ray-cast scan (binned like cloud_to_scan, base frame), collision
// counting against the world = map occupied cells - clear polygons + active boxes.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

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

// --- optional realism: actuator, pose_error (absent = ideal) ---

namespace {
SimConfig withActuator(SimConfig c, double latency, double start_delay, double accel, double decel, double steer_rate,
                       bool zero_at_stop = false, double v_gain = 1.0) {
  c.actuator.latency_s = latency; c.actuator.start_delay_s = start_delay; c.actuator.accel = accel; c.actuator.decel = decel;
  c.actuator.steer_rate = steer_rate; c.actuator.steer_zero_at_stop = zero_at_stop; c.actuator.v_gain = v_gain;
  return c;
}
std::string writeTmp(const char* name, const std::string& text) {
  const char* t = std::getenv("TMPDIR");
  const std::string path = std::string(t ? t : "/tmp") + "/" + name;
  FILE* f = std::fopen(path.c_str(), "w");
  std::fputs(text.c_str(), f);
  std::fclose(f);
  return path;
}
const char* kFp = R"("map_yaml":"/x/map.yaml","footprint":[[0.1,0.1],[0.1,-0.1],[-0.1,-0.1],[-0.1,0.1]])";
}  // namespace

TEST(Sim2DRealism, AbsentIsIdeal) {
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_ideal_test.json", std::string("{") + kFp + "}"), c, err)) << err;
  EXPECT_FALSE(c.actuator.active()); EXPECT_FALSE(c.pose_error.active());
  c.start = {0, 0, 0};
  Sim2D s(c, freeMap());
  drive(s, 0.0, 1.0, 0.2, 0.3);
  const auto p = s.pose(), m = s.measuredPose();
  EXPECT_EQ(p.x, m.x); EXPECT_EQ(p.y, m.y); EXPECT_EQ(p.yaw, m.yaw);
  EXPECT_EQ(s.v(), 0.2); EXPECT_EQ(s.w(), 0.3);
}

TEST(Sim2DRealism, Latency) {  // the command reaches the base 0.1 s later
  Sim2D s(withActuator(cfg(), 0.1, 0, 0, 0, 0), freeMap());
  drive(s, 0.0, 0.05, 0.2, 0.0);
  EXPECT_EQ(s.v(), 0.0);
  drive(s, 0.10, 1.0, 0.2, 0.0);
  EXPECT_NEAR(s.v(), 0.2, 1e-12);
  EXPECT_NEAR(s.pose().x, 0.19, 1e-6);  // 19 of the 20 steps (0.05..1.0) at 0.2 m/s
}

TEST(Sim2DRealism, StartDelayFromRest) {
  Sim2D s(withActuator(cfg(), 0, 0.5, 0, 0, 0), freeMap());
  drive(s, 0.0, 0.45, 0.2, 0.0);
  EXPECT_EQ(s.pose().x, 0.0);
  drive(s, 0.50, 1.0, 0.2, 0.0);
  EXPECT_NEAR(s.pose().x, 0.11, 1e-6);  // moving from the step at 0.5 s on
}

TEST(Sim2DRealism, AccelAndDecelLimits) {
  Sim2D s(withActuator(cfg(), 0, 0, 0.5, 0.8, 0), freeMap());
  drive(s, 0.0, 0.2, 0.2, 0.0);
  EXPECT_NEAR(s.v(), 0.1, 1e-9);  // 4 steps of 0.5 * 0.05
  drive(s, 0.25, 1.0, 0.2, 0.0);
  EXPECT_NEAR(s.v(), 0.2, 1e-9);
  drive(s, 1.05, 1.10, 0.0, 0.0);
  EXPECT_NEAR(s.v(), 0.2 - 2 * 0.8 * 0.05, 1e-9);
  drive(s, 1.15, 1.5, 0.0, 0.0);
  EXPECT_EQ(s.v(), 0.0);
}

TEST(Sim2DRealism, ReversalStopsThenWaitsTheStartDelay) {
  Sim2D s(withActuator(cfg(), 0, 0.3, 0, 0, 0), freeMap());
  drive(s, 0.0, 1.0, 0.2, 0.0);
  EXPECT_NEAR(s.v(), 0.2, 1e-12);
  drive(s, 1.05, 1.05, -0.2, 0.0);
  EXPECT_EQ(s.v(), 0.0);           // through 0 first
  drive(s, 1.10, 1.30, -0.2, 0.0);
  EXPECT_EQ(s.v(), 0.0);           // then the start delay
  drive(s, 1.35, 1.6, -0.2, 0.0);
  EXPECT_NEAR(s.v(), -0.2, 1e-12);
}

TEST(Sim2DRealism, VGain) {
  Sim2D s(withActuator(cfg(), 0, 0, 0, 0, 0, false, 0.9), freeMap());
  drive(s, 0.0, 1.0, 0.2, 0.4);
  EXPECT_NEAR(s.v(), 0.18, 1e-12);
  EXPECT_NEAR(s.w(), 0.36, 1e-12);  // differential: the commanded curvature w / v
}

TEST(Sim2DRealism, AckermannSteerRateAndZeroAtStop) {
  const double L = 0.6, d = 0.2, w = 0.2 * std::tan(d) / L;
  Sim2D s(withActuator(ackCfg(), 0, 0, 0, 0, 0.4, true), freeMap());
  drive(s, 0.0, 0.25, 0.2, w);
  EXPECT_NEAR(s.steering(), 0.1, 1e-9);  // 5 steps of 0.4 rad/s
  EXPECT_NEAR(s.w(), 0.2 * std::tan(0.1) / L, 1e-9);
  drive(s, 0.30, 1.0, 0.2, w);
  EXPECT_NEAR(s.steering(), d, 1e-9);
  drive(s, 1.05, 1.25, 0.0, 0.0);        // v 0: the wheels go back to centre at the steering rate
  EXPECT_NEAR(s.steering(), d - 0.1, 1e-9);
  EXPECT_EQ(s.w(), 0.0);
  Sim2D k(withActuator(ackCfg(), 0, 0, 0, 0, 0.4, false), freeMap());  // without: the angle stays at a stop
  drive(k, 0.0, 1.0, 0.2, w);
  drive(k, 1.05, 2.0, 0.0, 0.0);
  EXPECT_NEAR(k.steering(), d, 1e-9);
}

TEST(Sim2DRealism, PoseErrorLeavesTheTruth) {
  SimConfig e = cfg(); e.pose_error.drift_xy = 0.03; e.pose_error.drift_yaw = 0.01; e.pose_error.white_xy = 0.01;
  e.pose_error.white_yaw = 0.005;
  Sim2D a(cfg(), freeMap()), b(e, freeMap());
  double dmax = 0;
  for (double t = 0; t <= 5.0 + 1e-9; t += 0.05) {
    a.setCmd(t, 0.2, 0.3); b.setCmd(t, 0.2, 0.3); a.step(t); b.step(t);
    const auto m = b.measuredPose();
    dmax = std::max(dmax, std::hypot(m.x - b.pose().x, m.y - b.pose().y));
    ASSERT_EQ(a.pose().x, b.pose().x); ASSERT_EQ(a.pose().y, b.pose().y); ASSERT_EQ(a.pose().yaw, b.pose().yaw);
  }
  EXPECT_GT(dmax, 0.005);
}

TEST(Sim2DRealism, PoseErrorSeeded) {
  SimConfig e = cfg(); e.pose_error.drift_xy = 0.03; e.pose_error.white_yaw = 0.01; e.pose_error.seed = 7;
  SimConfig o = e; o.pose_error.seed = 8;
  Sim2D a(e, freeMap()), b(e, freeMap()), c(o, freeMap());
  bool differs = false;
  for (double t = 0; t <= 2.0 + 1e-9; t += 0.05) {
    for (Sim2D* s : {&a, &b, &c}) { s->setCmd(t, 0.2, 0.0); s->step(t); }
    const auto ma = a.measuredPose(), mb = b.measuredPose(), mc = c.measuredPose();
    ASSERT_EQ(ma.x, mb.x); ASSERT_EQ(ma.yaw, mb.yaw);
    differs = differs || ma.x != mc.x;
  }
  EXPECT_TRUE(differs);
}

TEST(Sim2DRealism, DriftHeldAtRestAndStationarySigma) {
  SimConfig e = cfg(); e.pose_error.drift_xy = 0.025; e.pose_error.drift_yaw = 0.01; e.pose_error.tau_s = 1.0;
  Sim2D s(e, freeMap());
  double sx = 0, sxx = 0, syaw = 0; int n = 0;
  double t = 0;
  for (; t <= 400.0; t += 0.05) {  // a circle (radius 0.4 m) for 400 s: ~400 time constants
    s.setCmd(t, 0.2, 0.5); s.step(t);
    if (t < 5) continue;
    const auto m = s.measuredPose(), p = s.pose();
    const double ex = m.x - p.x, ey = std::remainder(m.yaw - p.yaw, 2 * M_PI);
    sx += ex; sxx += ex * ex; syaw += ey * ey; ++n;
  }
  const double sd = std::sqrt(sxx / n - (sx / n) * (sx / n));
  EXPECT_NEAR(sd, 0.025, 0.025 * 0.2);
  EXPECT_NEAR(std::sqrt(syaw / n), 0.01, 0.01 * 0.2);
  for (; t <= 401.0; t += 0.05) { s.setCmd(t, 0.0, 0.0); s.step(t); }  // stop
  const auto m0 = s.measuredPose();
  for (; t <= 405.0; t += 0.05) { s.setCmd(t, 0.0, 0.0); s.step(t); }
  const auto m1 = s.measuredPose();
  EXPECT_EQ(m0.x, m1.x); EXPECT_EQ(m0.yaw, m1.yaw);  // no white noise: the held drift, the pose does not move
}

TEST(SimConfig, LoadsRealism) {
  SimConfig c; std::string err;
  const std::string p = writeTmp("sim2d_realism_test.json", std::string("{") + kFp + R"(,
    "actuator":{"latency_s":0.1,"start_delay_s":0.5,"accel":0.5,"decel":0.8,"steer_rate":0.4,"steer_zero_at_stop":true,"v_gain":0.9},
    "pose_error":{"white_xy":0.008,"white_yaw":0.004,"drift_xy":0.025,"drift_yaw":0.01,"tau_s":1.5,"seed":3}})");
  ASSERT_TRUE(loadSimConfig(p, c, err)) << err;
  EXPECT_DOUBLE_EQ(c.actuator.latency_s, 0.1); EXPECT_DOUBLE_EQ(c.actuator.start_delay_s, 0.5);
  EXPECT_DOUBLE_EQ(c.actuator.accel, 0.5); EXPECT_DOUBLE_EQ(c.actuator.decel, 0.8);
  EXPECT_DOUBLE_EQ(c.actuator.steer_rate, 0.4); EXPECT_TRUE(c.actuator.steer_zero_at_stop);
  EXPECT_DOUBLE_EQ(c.actuator.v_gain, 0.9);
  EXPECT_DOUBLE_EQ(c.pose_error.white_xy, 0.008); EXPECT_DOUBLE_EQ(c.pose_error.white_yaw, 0.004);
  EXPECT_DOUBLE_EQ(c.pose_error.drift_xy, 0.025); EXPECT_DOUBLE_EQ(c.pose_error.drift_yaw, 0.01);
  EXPECT_DOUBLE_EQ(c.pose_error.tau_s, 1.5); EXPECT_EQ(c.pose_error.seed, 3u);
  EXPECT_TRUE(c.actuator.active()); EXPECT_TRUE(c.pose_error.active());
  SimConfig d;  // decel without accel: each its own value
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_realism_test2.json", std::string("{") + kFp + R"(,"actuator":{"accel":0.5}})"), d, err)) << err;
  EXPECT_DOUBLE_EQ(d.actuator.decel, 0.0);
}

TEST(SimConfig, BadRealismIsAnError) {
  auto load = [&](const std::string& extra, std::string& err) {
    SimConfig c;
    return loadSimConfig(writeTmp("sim2d_badrealism_test.json", std::string("{") + kFp + "," + extra + "}"), c, err);
  };
  std::string err;
  EXPECT_FALSE(load(R"("actuator":{"latency":0.1})", err));
  EXPECT_NE(err.find("actuator.latency"), std::string::npos) << err;
  EXPECT_FALSE(load(R"("pose_error":{"noise_xy":0.1})", err));
  EXPECT_NE(err.find("pose_error.noise_xy"), std::string::npos) << err;
  EXPECT_FALSE(load(R"("actuator":{"accel":-1})", err));
  EXPECT_NE(err.find("actuator"), std::string::npos) << err;
  EXPECT_FALSE(load(R"("actuator":{"v_gain":0})", err));
  EXPECT_FALSE(load(R"("pose_error":{"tau_s":0})", err));
  EXPECT_NE(err.find("pose_error"), std::string::npos) << err;
  EXPECT_FALSE(load(R"("pose_error":[1])", err));
}

TEST(Sim2DSelfPoints, AddedToTheScanAndFilteredBySelfFilter) {  // Hunter SE 2026-11-29: the scan sees the rear edge
  auto count = [](const nav_costmap::LaserScan& s, double x, double y) {
    int n = 0;
    for (const auto& q : nav_costmap::scanToPoints(s)) n += std::hypot(q[0] - x, q[1] - y) < 0.01 ? 1 : 0;
    return n;
  };
  SimConfig c = cfg();
  c.self_points.points = {{-0.33, -0.10}, {-0.32, -0.14}};
  {
    Sim2D s(c, freeMap());  // free map: the body points are the only points
    const auto sc = s.scan(0.0);
    EXPECT_EQ(count(sc, -0.33, -0.10), 1); EXPECT_EQ(count(sc, -0.32, -0.14), 1);
    EXPECT_EQ(nav_costmap::scanToPoints(sc).size(), 2u);
  }
  c.scan.self_filter = {{0.14, 0.25}, {0.14, -0.25}, {-0.36, -0.25}, {-0.36, 0.25}};  // outline grown by 0.05
  {
    Sim2D s(c, freeMap());
    EXPECT_TRUE(nav_costmap::scanToPoints(s.scan(0.0)).empty());
  }
  c.scan.self_filter.clear();
  c.self_points.dropout = 0.5;
  {
    Sim2D s(c, freeMap()), t(c, freeMap());
    int n = 0, same = 0;
    for (int k = 0; k < 200; ++k) {
      const auto a = nav_costmap::scanToPoints(s.scan(k * 0.1)), b = nav_costmap::scanToPoints(t.scan(k * 0.1));
      n += static_cast<int>(a.size()); same += a.size() == b.size() ? 1 : 0;
    }
    EXPECT_GT(n, 150); EXPECT_LT(n, 250);  // ~ 400 * 0.5
    EXPECT_EQ(same, 200);                  // seeded: the same flicker
  }
  {  // the pose error sequence does not depend on self_points
    SimConfig e = cfg(); e.pose_error.white_xy = 0.01;
    SimConfig f = e; f.self_points = c.self_points;
    Sim2D a(e, freeMap()), b(f, freeMap());
    for (int k = 0; k < 20; ++k) {
      a.scan(k * 0.1); b.scan(k * 0.1);
      EXPECT_EQ(a.measuredPose().x, b.measuredPose().x);
    }
  }
}

TEST(SimConfig, LoadsSelfPointsAndSelfFilter) {
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_self_test.json", std::string("{") + kFp + R"(,
    "self_points":{"points":[[-0.15,-0.08],[-0.17,-0.09]],"dropout":0.6},
    "scan":{"self_filter":[[0.72,0.37],[0.72,-0.37],[-0.2,-0.37],[-0.2,0.37]]}})"), c, err)) << err;
  ASSERT_EQ(c.self_points.points.size(), 2u); EXPECT_DOUBLE_EQ(c.self_points.points[1][0], -0.17);
  EXPECT_DOUBLE_EQ(c.self_points.dropout, 0.6); EXPECT_EQ(c.scan.self_filter.size(), 4u);
  auto bad = [&](const std::string& extra) {
    SimConfig d;
    return !loadSimConfig(writeTmp("sim2d_self_bad.json", std::string("{") + kFp + "," + extra + "}"), d, err);
  };
  EXPECT_TRUE(bad(R"("self_points":{"points":[]})"));
  EXPECT_TRUE(bad(R"("self_points":{"points":[[0,0]],"dropout":1.0})"));
  EXPECT_TRUE(bad(R"("self_points":{"points":[[0,0]],"drop":0.1})"));
  EXPECT_NE(err.find("self_points.drop"), std::string::npos) << err;
  EXPECT_TRUE(bad(R"("self_points":{"dropout":0.1})"));
  EXPECT_TRUE(bad(R"("scan":{"self_filter":[[0,0],[1,0]]})"));
  SimConfig none;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_self_none.json", std::string("{") + kFp + "}"), none, err)) << err;
  EXPECT_TRUE(none.self_points.points.empty()); EXPECT_TRUE(none.scan.self_filter.empty());
}

// --- nav modules P2: a 2D lidar scan in the sensor frame (scan.sensor/v1, docs/SENSOR_CONTRACT.md) ---
namespace {
// walls: x in [3.0, 3.05) (column 80) and x in [-0.5, -0.45) (column 10); the robot at (1, 0, 0)
OccupancyGrid twoWalls() {
  auto g = freeMap();
  for (int y = 0; y < g.height; ++y) { g.at(80, y) = 100; g.at(10, y) = 100; }
  return g;
}
SimConfig sensorCfg(double range_max = 12.0) {
  SimConfig c = cfg();
  c.start = {1.0, 0.0, 0.0};
  c.scan_sensor.enabled = true;
  c.scan_sensor.mount = {0.2, 0.0, M_PI};   // on the front, looking backwards (a rear-facing 2D lidar)
  c.scan_sensor.n = 720;
  c.scan_sensor.range_max = range_max;
  return c;
}
}  // namespace

TEST(Sim2DScanSensor, SeesTheWallAtTheMountedRangeAndBearing) {
  Sim2D s(sensorCfg(), twoWalls());
  s.step(0.0);
  const auto sc = s.scanSensor(1000.0);
  ASSERT_EQ(sc.ranges.size(), 720u);
  EXPECT_NEAR(sc.angle_min, -M_PI, 1e-6);
  EXPECT_NEAR(sc.angle_increment, 2 * M_PI / 720, 1e-6);
  // sensor angle 0 (i = n/2) is the sensor's +x: the world's -x for this mount -> the wall at x = -0.45, from x = 1.2
  EXPECT_NEAR(sc.ranges[360], 1.65, 0.05);
  // sensor angle -pi (i = 0) is the sensor's -x: the world's +x -> the wall at x = 3.0
  EXPECT_NEAR(sc.ranges[0], 1.8, 0.05);
}

TEST(Sim2DScanSensor, OutOfRangeIsInfinity) {
  Sim2D s(sensorCfg(0.5), twoWalls());
  s.step(0.0);
  const auto sc = s.scanSensor(1000.0);
  for (float r : sc.ranges) EXPECT_TRUE(std::isinf(r) && r > 0);
}

TEST(Sim2DScanSensor, SerializesTheContractLayout) {
  Sim2D s(sensorCfg(), twoWalls());
  s.step(0.0);
  const auto sc = s.scanSensor(1234.5);
  const std::string b = serializeScanSensor(sc);
  ASSERT_EQ(b.size(), 40u + 4u * 720u);
  double stamp, scan_time; float f[5]; uint32_t n;
  std::memcpy(&stamp, b.data(), 8); std::memcpy(&scan_time, b.data() + 8, 8);
  std::memcpy(f, b.data() + 16, 20); std::memcpy(&n, b.data() + 36, 4);
  EXPECT_DOUBLE_EQ(stamp, 1234.5); EXPECT_DOUBLE_EQ(scan_time, 0.0);   // the sweep takes no time
  EXPECT_NEAR(f[0], -M_PI, 1e-6);                 // angle_min
  EXPECT_NEAR(f[1], 2 * M_PI / 720, 1e-7);        // angle_increment
  EXPECT_FLOAT_EQ(f[2], 0.0f);                     // time_increment: every ray at the cast instant
  EXPECT_FLOAT_EQ(f[3], 0.15f); EXPECT_FLOAT_EQ(f[4], 12.0f);   // range_min, range_max
  EXPECT_EQ(n, 720u);
  float r360; std::memcpy(&r360, b.data() + 40 + 4 * 360, 4);
  EXPECT_FLOAT_EQ(r360, sc.ranges[360]);
}

TEST(SimConfig, LoadsScanSensor) {
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_scansensor_test.json", std::string("{") + kFp + R"(,
    "scan_sensor":{"mount":[0.08,0.0,180],"n":360,"range_min":0.2,"range_max":10.0,"noise_sigma":0.01,"period_ticks":4}})"), c, err)) << err;
  EXPECT_TRUE(c.scan_sensor.enabled);
  EXPECT_DOUBLE_EQ(c.scan_sensor.mount[0], 0.08); EXPECT_NEAR(c.scan_sensor.mount[2], M_PI, 1e-12);
  EXPECT_EQ(c.scan_sensor.n, 360); EXPECT_DOUBLE_EQ(c.scan_sensor.range_min, 0.2);
  EXPECT_DOUBLE_EQ(c.scan_sensor.range_max, 10.0); EXPECT_DOUBLE_EQ(c.scan_sensor.noise_sigma, 0.01);
  EXPECT_EQ(c.scan_sensor.period_ticks, 4);
  SimConfig d;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_scansensor_test2.json", std::string("{") + kFp + "}"), d, err)) << err;
  EXPECT_FALSE(d.scan_sensor.enabled);
}

TEST(SimConfig, BadScanSensorIsAnError) {
  auto load = [&](const std::string& g, std::string& err) {
    SimConfig c;
    return loadSimConfig(writeTmp("sim2d_badscansensor_test.json", std::string("{") + kFp + ",\"scan_sensor\":" + g + "}"), c, err);
  };
  std::string err;
  EXPECT_FALSE(load(R"({"mount":[0,0,0],"rate_hz":10})", err)); EXPECT_NE(err.find("scan_sensor.rate_hz"), std::string::npos) << err;
  EXPECT_FALSE(load(R"({"mount":[0,0,0],"n":0})", err)); EXPECT_NE(err.find("scan_sensor"), std::string::npos) << err;
  EXPECT_FALSE(load(R"({"mount":[0,0,0],"range_min":2,"range_max":1})", err)); EXPECT_NE(err.find("scan_sensor"), std::string::npos) << err;
  EXPECT_FALSE(load(R"({"mount":[0,0,0],"period_ticks":0})", err)); EXPECT_NE(err.find("scan_sensor"), std::string::npos) << err;
  EXPECT_FALSE(load(R"({"n":360})", err)); EXPECT_NE(err.find("scan_sensor.mount"), std::string::npos) << err;
}

// --- nav modules P2: wheel odometry (odom.wheel/v2), the monotonic clock of the new outputs ---
TEST(WheelOdom, IdealFollowsTheTruth) {
  Sim2D s(cfg(), freeMap());
  WheelOdom o(OdomConfig{true, 1.0, 0.0, 0.0, 1});
  double last = 0.0;
  for (double t = 0.0; t <= 6.0 + 1e-9; t += 0.05) {
    s.setCmd(t, t < 3.0 ? 0.3 : 0.2, t < 3.0 ? 0.0 : 0.4);
    s.step(t);
    o.step(t - last, s.v(), s.w());
    last = t;
  }
  // the sim integrates the speed of each step; the odometry integrates the same (v, w) over the same dt
  EXPECT_NEAR(o.pose().x, s.pose().x, 1e-9); EXPECT_NEAR(o.pose().y, s.pose().y, 1e-9);
  EXPECT_NEAR(o.pose().yaw, s.pose().yaw, 1e-9);
}

TEST(WheelOdom, WGainScalesTheTurning) {
  WheelOdom o(OdomConfig{true, 1.136, 0.0, 0.0, 1});
  for (int i = 0; i < 100; ++i) o.step(0.05, 0.0, (M_PI / 2) / 5.0);   // 90 deg in place over 5 s
  EXPECT_NEAR(o.pose().yaw * 180 / M_PI, 102.24, 0.1);
  EXPECT_NEAR(o.w(), 1.136 * (M_PI / 2) / 5.0, 1e-12);
}

TEST(WheelOdom, NoiseIsSeeded) {
  auto run = [](unsigned seed) {
    WheelOdom o(OdomConfig{true, 1.0, 0.02, 0.01, seed});
    for (int i = 0; i < 200; ++i) o.step(0.05, 0.3, 0.2);
    return o.pose();
  };
  const auto a = run(5), b = run(5), c = run(6);
  EXPECT_DOUBLE_EQ(a.x, b.x); EXPECT_DOUBLE_EQ(a.yaw, b.yaw);
  EXPECT_NE(a.x, c.x);
}

TEST(SimConfig, LoadsOdomAndRejectsBadOdom) {
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_odom_test.json", std::string("{") + kFp +
      R"(,"odom":{"w_gain":1.136,"sigma_v":0.01,"sigma_w":0.02,"seed":9}})"), c, err)) << err;
  EXPECT_TRUE(c.odom.enabled); EXPECT_DOUBLE_EQ(c.odom.w_gain, 1.136);
  EXPECT_DOUBLE_EQ(c.odom.sigma_v, 0.01); EXPECT_DOUBLE_EQ(c.odom.sigma_w, 0.02); EXPECT_EQ(c.odom.seed, 9u);
  SimConfig d;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_odom_test2.json", std::string("{") + kFp + "}"), d, err)) << err;
  EXPECT_FALSE(d.odom.enabled);
  auto bad = [&](const char* g) {
    SimConfig e;
    return !loadSimConfig(writeTmp("sim2d_badodom_test.json", std::string("{") + kFp + ",\"odom\":" + g + "}"), e, err) &&
           err.find("odom") != std::string::npos;
  };
  EXPECT_TRUE(bad(R"({"gain":1.1})")) << err;
  EXPECT_TRUE(bad(R"({"w_gain":0})")) << err;
  EXPECT_TRUE(bad(R"({"sigma_v":-0.1})")) << err;
}

TEST(Sim2DScanSensor, StampIsTheMonotonicClock) {   // Review Focus 5: absolute CLOCK_MONOTONIC, not since process start
  const double m = monoNow();
  const double ref = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  EXPECT_LT(std::fabs(m - ref), 1.0);
  EXPECT_GT(m, 5.0);   // the system has been up > 5 s; a clock counted from the process start reads < 1 s here
}

// P2 final review: every ray is cast at one pose, so the scan says so (time_increment 0, stamp = that instant);
// consumers that undo the motion within a revolution (per-ray times) then do not shear a simulated scan. The sweep's
// duration (scan_time, SENSOR_CONTRACT) is 0 too, so a consumer that ends the sweep at stamp + scan_time ends it at the
// cast instant: with the period there (P2), carto2d timed each scan a period late and dropped every scan that came a
// little under one period after the previous one (its points were earlier than that scan's end; P3: 5 Hz poses
// from 10 Hz scans).
TEST(Sim2DScanSensor, RaysShareTheCastInstant) {
  Sim2D s(sensorCfg(), twoWalls());
  s.step(0.0);
  const auto sc = s.scanSensor(1234.5);
  EXPECT_DOUBLE_EQ(sc.stamp, 1234.5);
  EXPECT_DOUBLE_EQ(sc.scan_time, 0.0);
  EXPECT_FLOAT_EQ(sc.time_increment, 0.0f);
}

// --- nav modules P3: scan dropout (spec 15: the simulated scan must not be ideal) ---
TEST(Sim2DScanSensor, DropoutBlanksAboutThatFractionOfTheHits) {
  auto cfg = sensorCfg(); cfg.scan_sensor.dropout = 0.25;
  Sim2D s(cfg, twoWalls()); s.step(0.0);
  Sim2D ideal(sensorCfg(), twoWalls()); ideal.step(0.0);
  const auto a = s.scanSensor(1.0), b = ideal.scanSensor(1.0);
  int hits = 0, blanked = 0;
  for (size_t i = 0; i < b.ranges.size(); ++i) {
    if (!std::isfinite(b.ranges[i])) continue;
    ++hits; blanked += std::isinf(a.ranges[i]) ? 1 : 0;
  }
  ASSERT_GT(hits, 100);
  EXPECT_NEAR(double(blanked) / hits, 0.25, 0.07);
}

TEST(Sim2DScanSensor, NoDropoutIsTheIdealScanBitForBit) {
  auto cfg = sensorCfg(); cfg.scan_sensor.noise_sigma = 0.02; cfg.scan_sensor.dropout = 0.0;
  auto ref = sensorCfg(); ref.scan_sensor.noise_sigma = 0.02;
  Sim2D a(cfg, twoWalls()), b(ref, twoWalls()); a.step(0.0); b.step(0.0);
  for (int k = 0; k < 3; ++k) {
    const auto x = a.scanSensor(1.0), y = b.scanSensor(1.0);
    ASSERT_EQ(x.ranges.size(), y.ranges.size());
    for (size_t i = 0; i < x.ranges.size(); ++i)
      ASSERT_TRUE(x.ranges[i] == y.ranges[i] || (std::isinf(x.ranges[i]) && std::isinf(y.ranges[i]))) << i;
  }
}

TEST(SimConfig, LoadsScanSensorDropout) {
  SimConfig c; std::string err;
  ASSERT_TRUE(loadSimConfig(writeTmp("sim2d_dropout_test.json", std::string("{") + kFp + R"(,
    "scan_sensor":{"mount":[0.08,0.0,180],"dropout":0.05}})"), c, err)) << err;
  EXPECT_DOUBLE_EQ(c.scan_sensor.dropout, 0.05);
}

TEST(SimConfig, DropoutOutOfRangeIsALoadError) {
  for (const char* v : {"1.0", "-0.1"}) {
    SimConfig c; std::string err;
    EXPECT_FALSE(loadSimConfig(writeTmp("sim2d_baddropout_test.json", std::string("{") + kFp +
                                        R"(,"scan_sensor":{"mount":[0,0,0],"dropout":)" + v + "}}"), c, err)) << v;
    EXPECT_NE(err.find("dropout"), std::string::npos) << err;
  }
}
