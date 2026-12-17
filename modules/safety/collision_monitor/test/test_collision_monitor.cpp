#include "collision_monitor.h"

#include <cmath>
#include <gtest/gtest.h>
#include <limits>

using namespace collision_monitor;

namespace {

constexpr double kPi = 3.14159265358979323846;

// Build a LaserScan with 360 rays (1 deg resolution) populated with the given (x, y) obstacle points.
nav_costmap::LaserScan makeScanFromPoints(
    const std::vector<std::array<double, 2>>& pts) {
  constexpr int kRays = 720;  // 0.5 deg resolution
  nav_costmap::LaserScan s;
  s.stamp = 0.0;
  s.angle_min = -static_cast<float>(kPi);
  s.angle_increment = static_cast<float>(2.0 * kPi / kRays);
  s.range_min = 0.05f;
  s.range_max = 10.0f;
  s.ranges.assign(kRays, std::numeric_limits<float>::infinity());

  for (const auto& pt : pts) {
    const double r = std::hypot(pt[0], pt[1]);
    double a = std::atan2(pt[1], pt[0]);
    int idx = static_cast<int>(std::round((a - s.angle_min) / s.angle_increment));
    idx = ((idx % kRays) + kRays) % kRays;
    if (r < s.ranges[idx]) {
      s.ranges[idx] = static_cast<float>(r);
    }
  }
  return s;
}

std::vector<std::array<double, 2>> rectPoly(double xmin, double xmax,
                                            double ymin, double ymax) {
  return {{xmin, ymin}, {xmax, ymin}, {xmax, ymax}, {xmin, ymax}};
}

}  // namespace

TEST(CollisionMonitor, FailClosedOnNoScanAndStaleScan) {
  MonitorParams p;
  p.enabled = true;
  p.scan_timeout_s = 1.0;
  CollisionMonitor mon(p);

  // Never received scan -> fail-closed stop
  auto r_no = mon.evaluate(1.0, 0.4, 0.0, 0.2);
  EXPECT_TRUE(r_no.stopped);
  EXPECT_DOUBLE_EQ(r_no.speed_scale, 0.0);
  EXPECT_DOUBLE_EQ(r_no.vx, 0.0);
  EXPECT_DOUBLE_EQ(r_no.vy, 0.0);
  EXPECT_DOUBLE_EQ(r_no.wz, 0.0);
  EXPECT_EQ(r_no.reason, "no_scan");

  // Receive empty scan at t=1.0 -> fresh at t=1.5
  mon.onScan(1.0, makeScanFromPoints({}));
  auto r_ok = mon.evaluate(1.5, 0.4, 0.0, 0.2);
  EXPECT_FALSE(r_ok.stopped);
  EXPECT_DOUBLE_EQ(r_ok.speed_scale, 1.0);
  EXPECT_DOUBLE_EQ(r_ok.vx, 0.4);
  EXPECT_EQ(r_ok.reason, "ok");

  // Stale at t=2.2 (dt=1.2 > 1.0) -> fail-closed stop
  auto r_stale = mon.evaluate(2.2, 0.4, 0.0, 0.2);
  EXPECT_TRUE(r_stale.stopped);
  EXPECT_DOUBLE_EQ(r_stale.speed_scale, 0.0);
  EXPECT_DOUBLE_EQ(r_stale.vx, 0.0);
  EXPECT_DOUBLE_EQ(r_stale.wz, 0.0);
  EXPECT_EQ(r_stale.reason, "stale_scan");
}

TEST(CollisionMonitor, StopZoneRespectsMinPointsThreshold) {
  MonitorParams p;
  p.enabled = true;
  p.scan_timeout_s = 1.0;
  ZoneConfig stop;
  stop.name = "stop";
  stop.action = ZoneAction::Stop;
  stop.shape = ShapeType::Polygon;
  stop.polygon = rectPoly(-0.4, 0.5, -0.35, 0.35);
  stop.min_points = 4;
  p.zones.push_back(stop);

  CollisionMonitor mon(p);

  // 3 points inside (< min_points=4) -> pass
  mon.onScan(1.0, makeScanFromPoints({{0.40, -0.10}, {0.40, 0.00}, {0.40, 0.10}}));
  auto r3 = mon.evaluate(1.05, 0.3, 0.0, 0.0);
  EXPECT_FALSE(r3.stopped);
  EXPECT_DOUBLE_EQ(r3.speed_scale, 1.0);
  EXPECT_EQ(r3.reason, "ok");

  // 4 points inside (>= min_points=4) -> stop
  mon.onScan(1.1, makeScanFromPoints(
                      {{0.40, -0.15}, {0.40, -0.05}, {0.40, 0.05}, {0.40, 0.15}}));
  auto r4 = mon.evaluate(1.15, 0.3, 0.0, 0.1);
  EXPECT_TRUE(r4.stopped);
  EXPECT_DOUBLE_EQ(r4.speed_scale, 0.0);
  EXPECT_DOUBLE_EQ(r4.vx, 0.0);
  EXPECT_DOUBLE_EQ(r4.wz, 0.0);
  EXPECT_EQ(r4.active_zone, "stop");
  EXPECT_EQ(r4.reason, "collision_stop:stop");
}

TEST(CollisionMonitor, SlowdownZoneScalesAllAxesProportionally) {
  MonitorParams p;
  p.enabled = true;
  p.scan_timeout_s = 1.0;
  ZoneConfig slow;
  slow.name = "slow";
  slow.action = ZoneAction::Slowdown;
  slow.shape = ShapeType::Circle;
  slow.radius = 0.8;
  slow.min_points = 4;
  slow.slowdown_ratio = 0.5;
  p.zones.push_back(slow);

  CollisionMonitor mon(p);
  mon.onScan(1.0, makeScanFromPoints(
                      {{0.60, -0.15}, {0.60, -0.05}, {0.60, 0.05}, {0.60, 0.15}}));

  auto r = mon.evaluate(1.05, 0.4, 0.1, 0.6);
  EXPECT_FALSE(r.stopped);
  EXPECT_TRUE(r.slowed);
  EXPECT_NEAR(r.speed_scale, 0.5, 1e-9);
  EXPECT_NEAR(r.vx, 0.2, 1e-9);
  EXPECT_NEAR(r.vy, 0.05, 1e-9);
  EXPECT_NEAR(r.wz, 0.3, 1e-9);
  EXPECT_EQ(r.active_zone, "slow");
  EXPECT_EQ(r.reason, "collision_slow:slow");
}

TEST(CollisionMonitor, ApproachScalesByTimeToCollisionForwardReverseAndSpinInPlace) {
  MonitorParams p;
  p.enabled = true;
  p.scan_timeout_s = 1.0;
  ZoneConfig app;
  app.name = "approach";
  app.action = ZoneAction::Approach;
  app.shape = ShapeType::Polygon;
  // Asymmetric/rectangular footprint: front +0.30, rear -0.30, left/right +-0.20
  app.polygon = rectPoly(-0.30, 0.30, -0.20, 0.20);
  app.min_points = 4;
  app.time_before_collision_s = 1.0;
  app.simulation_time_step_s = 0.1;
  p.zones.push_back(app);

  CollisionMonitor mon(p);

  // 1) Forward vx=0.5, 4 obstacle points at x=0.55m (clearance 0.25m -> hit around 0.5s, scale ~0.4..0.5)
  mon.onScan(1.0, makeScanFromPoints(
                      {{0.55, -0.12}, {0.55, -0.04}, {0.55, 0.04}, {0.55, 0.12}}));
  auto r_fwd = mon.evaluate(1.05, 0.5, 0.0, 0.0);
  EXPECT_FALSE(r_fwd.stopped);
  EXPECT_TRUE(r_fwd.slowed);
  EXPECT_GE(r_fwd.speed_scale, 0.4 - 1e-9);
  EXPECT_LE(r_fwd.speed_scale, 0.5 + 1e-9);
  EXPECT_EQ(r_fwd.reason, "collision_approach:approach");

  // Reversing away from front obstacle must NOT slow down
  auto r_away = mon.evaluate(1.05, -0.5, 0.0, 0.0);
  EXPECT_FALSE(r_away.stopped);
  EXPECT_FALSE(r_away.slowed);
  EXPECT_DOUBLE_EQ(r_away.speed_scale, 1.0);

  // 2) Reverse vx=-0.5, obstacle at x=-0.55m (rear clearance 0.25m) -> slows down
  mon.onScan(1.1, makeScanFromPoints(
                      {{-0.55, -0.12}, {-0.55, -0.04}, {-0.55, 0.04}, {-0.55, 0.12}}));
  auto r_rev = mon.evaluate(1.15, -0.5, 0.0, 0.0);
  EXPECT_FALSE(r_rev.stopped);
  EXPECT_TRUE(r_rev.slowed);
  EXPECT_GE(r_rev.speed_scale, 0.4 - 1e-9);
  EXPECT_LE(r_rev.speed_scale, 0.5 + 1e-9);
  EXPECT_EQ(r_rev.reason, "collision_approach:approach");

  // 3) Spin-in-place vx=0, wz=1.0:
  // Rectangular footprint half-extents (0.30, 0.20).
  // Place 4 points at r=0.29m with distinct angles 47, 49, 51, 53 deg:
  // initially all have y >= 0.29*sin(47 deg) = 0.212 > 0.20 (outside),
  // rotating CCW at +1.0 rad/s sweeps the front-left corner over all 4 by t~0.3s.
  auto polar = [](double r, double deg) -> std::array<double, 2> {
    double rad = deg * kPi / 180.0;
    return {r * std::cos(rad), r * std::sin(rad)};
  };
  mon.onScan(1.2, makeScanFromPoints(
                      {polar(0.29, 47.0), polar(0.29, 49.0),
                       polar(0.29, 51.0), polar(0.29, 53.0)}));
  auto r_spin = mon.evaluate(1.25, 0.0, 0.0, 1.0);
  EXPECT_FALSE(r_spin.stopped);
  EXPECT_TRUE(r_spin.slowed);
  EXPECT_LT(r_spin.speed_scale, 0.5);
  EXPECT_EQ(r_spin.reason, "collision_approach:approach");

  // Only 2 isolated noise points (< min_points=4) -> no slowdown
  mon.onScan(1.3, makeScanFromPoints({polar(0.29, 49.0), polar(0.29, 51.0)}));
  auto r_noise = mon.evaluate(1.35, 0.0, 0.0, 1.0);
  EXPECT_FALSE(r_noise.stopped);
  EXPECT_FALSE(r_noise.slowed);
  EXPECT_DOUBLE_EQ(r_noise.speed_scale, 1.0);
}

TEST(CollisionMonitor, SelfFilterDropsBodyPointsBeforeAllZones) {
  MonitorParams p;
  p.enabled = true;
  p.scan_timeout_s = 1.0;
  p.self_filter = rectPoly(-0.35, 0.35, -0.25, 0.25);

  ZoneConfig stop;
  stop.name = "stop";
  stop.action = ZoneAction::Stop;
  stop.shape = ShapeType::Polygon;
  stop.polygon = rectPoly(-0.45, 0.45, -0.35, 0.35);
  stop.min_points = 4;
  p.zones.push_back(stop);

  ZoneConfig slow;
  slow.name = "slow";
  slow.action = ZoneAction::Slowdown;
  slow.shape = ShapeType::Circle;
  slow.radius = 0.8;
  slow.min_points = 4;
  slow.slowdown_ratio = 0.5;
  p.zones.push_back(slow);

  ZoneConfig app;
  app.name = "approach";
  app.action = ZoneAction::Approach;
  app.shape = ShapeType::Polygon;
  app.polygon = rectPoly(-0.30, 0.30, -0.20, 0.20);
  app.min_points = 4;
  app.time_before_collision_s = 1.0;
  app.simulation_time_step_s = 0.1;
  p.zones.push_back(app);

  CollisionMonitor mon(p);
  std::vector<std::array<double, 2>> body_pts;
  for (int i = 0; i < 10; ++i) {
    body_pts.push_back({0.20 + 0.01 * i, -0.10 + 0.02 * i});
  }
  mon.onScan(1.0, makeScanFromPoints(body_pts));

  auto r = mon.evaluate(1.05, 0.4, 0.0, 0.2);
  EXPECT_FALSE(r.stopped);
  EXPECT_FALSE(r.slowed);
  EXPECT_DOUBLE_EQ(r.speed_scale, 1.0);
  EXPECT_EQ(r.reason, "ok");

  // Control: without self_filter, the exact same points must trigger stop
  p.self_filter.clear();
  CollisionMonitor mon_no_filter(p);
  mon_no_filter.onScan(1.0, makeScanFromPoints(body_pts));
  auto r_nf = mon_no_filter.evaluate(1.05, 0.4, 0.0, 0.2);
  EXPECT_TRUE(r_nf.stopped);
  EXPECT_EQ(r_nf.reason, "collision_stop:stop");
}

TEST(CollisionMonitor, StrictestZoneArbitrationWins) {
  MonitorParams p;
  p.enabled = true;
  p.scan_timeout_s = 1.0;

  ZoneConfig slow;
  slow.name = "slow";
  slow.action = ZoneAction::Slowdown;
  slow.shape = ShapeType::Circle;
  slow.radius = 1.0;
  slow.min_points = 4;
  slow.slowdown_ratio = 0.5;
  p.zones.push_back(slow);

  ZoneConfig app;
  app.name = "approach";
  app.action = ZoneAction::Approach;
  app.shape = ShapeType::Polygon;
  app.polygon = rectPoly(-0.30, 0.30, -0.20, 0.20);
  app.min_points = 4;
  app.time_before_collision_s = 1.0;
  app.simulation_time_step_s = 0.1;
  p.zones.push_back(app);

  ZoneConfig stop;
  stop.name = "stop";
  stop.action = ZoneAction::Stop;
  stop.shape = ShapeType::Polygon;
  stop.polygon = rectPoly(-0.40, 0.42, -0.30, 0.30);
  stop.min_points = 4;
  p.zones.push_back(stop);

  CollisionMonitor mon(p);

  // Obstacles at x=0.45m (outside stop x<=0.42, inside slow r=1.0, approach hit at ~0.3s -> scale=0.2..0.3 < 0.5)
  mon.onScan(1.0, makeScanFromPoints(
                      {{0.45, -0.10}, {0.45, -0.03}, {0.45, 0.03}, {0.45, 0.10}}));
  auto r1 = mon.evaluate(1.05, 0.5, 0.0, 0.0);
  EXPECT_FALSE(r1.stopped);
  EXPECT_TRUE(r1.slowed);
  EXPECT_LT(r1.speed_scale, 0.5);
  EXPECT_EQ(r1.active_zone, "approach");
  EXPECT_EQ(r1.reason, "collision_approach:approach");

  // Obstacles at x=0.38m (inside stop AND slowdown AND approach) -> stop wins
  mon.onScan(1.1, makeScanFromPoints(
                      {{0.38, -0.10}, {0.38, -0.03}, {0.38, 0.03}, {0.38, 0.10}}));
  auto r2 = mon.evaluate(1.15, 0.5, 0.0, 0.0);
  EXPECT_TRUE(r2.stopped);
  EXPECT_DOUBLE_EQ(r2.speed_scale, 0.0);
  EXPECT_EQ(r2.active_zone, "stop");
  EXPECT_EQ(r2.reason, "collision_stop:stop");
}

TEST(CollisionMonitor, ValidateRejectsMalformedZones) {
  std::string err;
  MonitorParams valid;
  valid.enabled = true;
  ZoneConfig z;
  z.name = "stop";
  z.action = ZoneAction::Stop;
  z.shape = ShapeType::Polygon;
  z.polygon = rectPoly(-0.4, 0.4, -0.3, 0.3);
  z.min_points = 4;
  valid.zones.push_back(z);
  EXPECT_TRUE(validateParams(valid, err));

  // Empty name
  {
    auto p = valid;
    p.zones[0].name.clear();
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // Polygon < 3 points
  {
    auto p = valid;
    p.zones[0].polygon = {{0.0, 0.0}, {1.0, 0.0}};
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // Circle radius <= 0
  {
    auto p = valid;
    p.zones[0].shape = ShapeType::Circle;
    p.zones[0].radius = 0.0;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // min_points < 1
  {
    auto p = valid;
    p.zones[0].min_points = 0;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // slowdown_ratio out of (0, 1)
  for (double bad : {0.0, -0.2, 1.0, 1.2}) {
    auto p = valid;
    p.zones[0].action = ZoneAction::Slowdown;
    p.zones[0].slowdown_ratio = bad;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // time_before_collision_s <= 0
  {
    auto p = valid;
    p.zones[0].action = ZoneAction::Approach;
    p.zones[0].time_before_collision_s = 0.0;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // simulation_time_step_s <= 0
  {
    auto p = valid;
    p.zones[0].action = ZoneAction::Approach;
    p.zones[0].simulation_time_step_s = -0.1;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // Tiny simulation_time_step_s / excessive step count (> 1000) rejected
  {
    auto p = valid;
    p.zones[0].action = ZoneAction::Approach;
    p.zones[0].time_before_collision_s = 1.0;
    p.zones[0].simulation_time_step_s = 1e-4;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  {
    auto p = valid;
    p.zones[0].action = ZoneAction::Approach;
    p.zones[0].time_before_collision_s = 20.0;
    p.zones[0].simulation_time_step_s = 0.01;  // 2000 steps > 1000
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
}

TEST(CollisionMonitor, CorruptScanHeaderDoesNotWipePointsOrResetWatchdog) {
  MonitorParams p;
  p.enabled = true;
  p.scan_timeout_s = 1.0;
  ZoneConfig stop;
  stop.name = "stop";
  stop.action = ZoneAction::Stop;
  stop.shape = ShapeType::Polygon;
  stop.polygon = rectPoly(-0.4, 0.5, -0.35, 0.35);
  stop.min_points = 4;
  p.zones.push_back(stop);

  CollisionMonitor mon(p);
  // Valid scan at t=1.0 puts 4 points inside stop zone
  mon.onScan(1.0, makeScanFromPoints(
                      {{0.40, -0.15}, {0.40, -0.05}, {0.40, 0.05}, {0.40, 0.15}}));
  ASSERT_TRUE(mon.evaluate(1.2, 0.3, 0.0, 0.0).stopped);

  // Corrupt scan with NaN angle_min at t=1.5 must be ignored:
  // 1) must NOT wipe existing obstacle points
  // 2) must NOT refresh last_scan_t_
  nav_costmap::LaserScan corrupt = makeScanFromPoints({});
  corrupt.angle_min = std::numeric_limits<float>::quiet_NaN();
  mon.onScan(1.5, corrupt);

  auto r_mid = mon.evaluate(1.8, 0.3, 0.0, 0.0);
  EXPECT_TRUE(r_mid.stopped);
  EXPECT_EQ(r_mid.reason, "collision_stop:stop");

  // At t=2.2 (1.2s after last VALID scan at t=1.0, only 0.7s after corrupt scan),
  // watchdog must still expire with stale_scan!
  auto r_stale = mon.evaluate(2.2, 0.3, 0.0, 0.0);
  EXPECT_TRUE(r_stale.stopped);
  EXPECT_EQ(r_stale.reason, "stale_scan");
}
