#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "gate_node_core.h"

using namespace cmd_gate_dora;
using nlohmann::json;

namespace {

constexpr double kPi = 3.14159265358979323846;

nav_costmap::LaserScan makeScan(const std::vector<std::array<double, 2>>& pts) {
  constexpr int kRays = 720;
  nav_costmap::LaserScan s;
  s.angle_min = -static_cast<float>(kPi);
  s.angle_increment = static_cast<float>(2.0 * kPi / kRays);
  s.range_min = 0.05f;
  s.range_max = 10.0f;
  s.ranges.assign(kRays, std::numeric_limits<float>::infinity());
  for (const auto& pt : pts) {
    const double r = std::hypot(pt[0], pt[1]);
    const double a = std::atan2(pt[1], pt[0]);
    int idx = static_cast<int>(std::round((a - s.angle_min) / s.angle_increment));
    idx = ((idx % kRays) + kRays) % kRays;
    if (r < s.ranges[idx]) s.ranges[idx] = static_cast<float>(r);
  }
  return s;
}

std::vector<std::array<double, 2>> rectPoly(double xmin, double xmax,
                                            double ymin, double ymax) {
  return {{xmin, ymin}, {xmax, ymin}, {xmax, ymax}, {xmin, ymax}};
}

std::string writeTempJson(const std::string& name, const json& j) {
  auto dir = std::filesystem::temp_directory_path() / "test_cmd_gate_safety";
  std::filesystem::create_directories(dir);
  auto path = dir / name;
  std::ofstream f(path);
  f << j.dump(2);
  return path.string();
}

SafetyPipelineConfig makeFullSafetyConfig() {
  SafetyPipelineConfig cfg;
  cfg.collision.enabled = true;
  cfg.collision.scan_timeout_s = 1.0;
  cfg.collision.min_range_m = 0.10;
  cfg.collision.max_range_m = 8.0;

  collision_monitor::ZoneConfig stop;
  stop.name = "stop";
  stop.action = collision_monitor::ZoneAction::Stop;
  stop.shape = collision_monitor::ShapeType::Polygon;
  stop.polygon = rectPoly(-0.4, 0.45, -0.35, 0.35);
  stop.min_points = 4;
  cfg.collision.zones.push_back(stop);

  collision_monitor::ZoneConfig slow;
  slow.name = "slowdown";
  slow.action = collision_monitor::ZoneAction::Slowdown;
  slow.shape = collision_monitor::ShapeType::Polygon;
  slow.polygon = rectPoly(-0.5, 0.90, -0.45, 0.45);
  slow.min_points = 4;
  slow.slowdown_ratio = 0.5;
  cfg.collision.zones.push_back(slow);

  cfg.smoother.enabled = true;
  cfg.smoother.default_dt_s = 0.05;
  cfg.smoother.max_dt_s = 0.25;
  cfg.smoother.max_velocity = {0.4, 0.0, 1.0};
  cfg.smoother.min_velocity = {0.0, 0.0, -1.0};
  cfg.smoother.max_accel = {1.0, 0.0, 2.0};
  cfg.smoother.max_decel = {-2.0, 0.0, -2.0};
  return cfg;
}

}  // namespace

TEST(GateSafetyPipeline, DisabledByDefaultMatchesLegacyBehavior) {
  GateParams p;
  p.max_vx = 0.3;
  p.max_wz = 0.8;
  GateNodeCore core(p);
  core.on_arm(0.0, true);
  core.on_status(0.0, 0);
  core.on_cmd(0.0, 0.25, 0.4);
  auto k = core.tick(0.05);
  EXPECT_EQ(k.reason, "ok");
  EXPECT_FALSE(k.safety_active);
  EXPECT_FALSE(k.smoothed);
  EXPECT_DOUBLE_EQ(k.speed_scale, 1.0);
  EXPECT_DOUBLE_EQ(k.cmd.vx, 0.25);
  EXPECT_DOUBLE_EQ(k.cmd.wz, 0.4);
}

TEST(GateSafetyPipeline, SmoothRampThenInstantZeroOnEstopDisarmLocLostAndCollisionStop) {
  GateParams p;
  p.max_vx = 0.4;
  p.max_wz = 1.0;
  GateNodeCore core(p, 0.5, makeFullSafetyConfig());
  core.on_arm(0.0, true);
  core.on_status(0.0, 0);
  core.on_scan(0.0, makeScan({}));  // clear scan
  core.on_cmd(0.0, 0.4, 0.0);

  // 1) Smooth acceleration ramp: 0.05, 0.10, 0.15, 0.20
  auto k1 = core.tick(0.05);
  EXPECT_EQ(k1.reason, "ok");
  EXPECT_TRUE(k1.safety_active);
  EXPECT_TRUE(k1.smoothed);
  EXPECT_NEAR(k1.cmd.vx, 0.05, 1e-9);

  core.on_status(0.10, 0); core.on_scan(0.10, makeScan({})); core.on_cmd(0.10, 0.4, 0.0);
  auto k2 = core.tick(0.10);
  EXPECT_NEAR(k2.cmd.vx, 0.10, 1e-9);

  core.on_status(0.15, 0); core.on_scan(0.15, makeScan({})); core.on_cmd(0.15, 0.4, 0.0);
  auto k3 = core.tick(0.15);
  EXPECT_NEAR(k3.cmd.vx, 0.15, 1e-9);

  core.on_status(0.20, 0); core.on_scan(0.20, makeScan({})); core.on_cmd(0.20, 0.4, 0.0);
  auto k4 = core.tick(0.20);
  EXPECT_NEAR(k4.cmd.vx, 0.20, 1e-9);

  // 2) Estop -> immediate zero in same tick, NO decel ramp
  core.on_estop(0.22, true);
  auto k_estop = core.tick(0.25);
  EXPECT_EQ(k_estop.reason, "estop");
  EXPECT_DOUBLE_EQ(k_estop.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(k_estop.cmd.wz, 0.0);

  // Release estop & re-arm -> must start from 0 (0.05 on first tick), no residual 0.20
  core.on_estop(0.30, false);
  core.on_arm(0.32, true);
  core.on_status(0.34, 0); core.on_scan(0.34, makeScan({})); core.on_cmd(0.34, 0.4, 0.0);
  auto k_rearm = core.tick(0.35);
  EXPECT_EQ(k_rearm.reason, "ok");
  EXPECT_NEAR(k_rearm.cmd.vx, 0.05, 1e-9);

  // Ramp to 0.20 again
  for (int i = 1; i <= 3; ++i) {
    double t = 0.35 + i * 0.05;
    core.on_status(t, 0); core.on_scan(t, makeScan({})); core.on_cmd(t, 0.4, 0.0);
    ASSERT_NEAR(core.tick(t).cmd.vx, 0.05 + i * 0.05, 1e-9);
  }

  // 3a) Disarm -> immediate zero, rearm starts from 0
  core.on_arm(0.52, false);
  auto k_dis = core.tick(0.55);
  EXPECT_EQ(k_dis.reason, "disarmed");
  EXPECT_DOUBLE_EQ(k_dis.cmd.vx, 0.0);

  core.on_arm(0.60, true);
  core.on_status(0.60, 0); core.on_scan(0.60, makeScan({})); core.on_cmd(0.60, 0.4, 0.0);
  EXPECT_NEAR(core.tick(0.65).cmd.vx, 0.05, 1e-9);
  core.on_status(0.70, 0); core.on_scan(0.70, makeScan({})); core.on_cmd(0.70, 0.4, 0.0);
  ASSERT_NEAR(core.tick(0.70).cmd.vx, 0.10, 1e-9);

  // 3b) Loc lost (not_localized) -> immediate zero, recovery starts from 0
  core.on_status(0.72, 2);
  auto k_loc = core.tick(0.75);
  EXPECT_EQ(k_loc.reason, "not_localized");
  EXPECT_DOUBLE_EQ(k_loc.cmd.vx, 0.0);

  core.on_status(0.80, 0); core.on_scan(0.80, makeScan({})); core.on_cmd(0.80, 0.4, 0.0);
  EXPECT_NEAR(core.tick(0.85).cmd.vx, 0.05, 1e-9);
  core.on_status(0.90, 0); core.on_scan(0.90, makeScan({})); core.on_cmd(0.90, 0.4, 0.0);
  core.tick(0.90);
  core.on_status(0.95, 0); core.on_scan(0.95, makeScan({})); core.on_cmd(0.95, 0.4, 0.0);
  ASSERT_NEAR(core.tick(0.95).cmd.vx, 0.15, 1e-9);

  // 3c & 4) Collision stop -> immediate zero, gate reason stays "ok", NEVER triggers cancel
  const auto stop_scan = makeScan({{0.35, -0.12}, {0.35, -0.04}, {0.35, 0.04}, {0.35, 0.12}});
  for (int i = 0; i < 6; ++i) {
    double t = 1.00 + i * 0.05;
    core.on_status(t, 0); core.on_scan(t, stop_scan); core.on_cmd(t, 0.4, 0.0);
    auto k_stop = core.tick(t);
    EXPECT_EQ(k_stop.reason, "ok");
    EXPECT_EQ(k_stop.collision_reason, "collision_stop:stop");
    EXPECT_DOUBLE_EQ(k_stop.speed_scale, 0.0);
    EXPECT_DOUBLE_EQ(k_stop.cmd.vx, 0.0);
    EXPECT_DOUBLE_EQ(k_stop.cmd.wz, 0.0);
    EXPECT_FALSE(k_stop.cancel);
  }

  // Obstacle clears -> starts from 0 smoothly (0.05 on first tick)
  core.on_status(1.30, 0); core.on_scan(1.30, makeScan({})); core.on_cmd(1.30, 0.4, 0.0);
  auto k_clear = core.tick(1.35);
  EXPECT_EQ(k_clear.reason, "ok");
  EXPECT_EQ(k_clear.collision_reason, "ok");
  EXPECT_DOUBLE_EQ(k_clear.speed_scale, 1.0);
  EXPECT_NEAR(k_clear.cmd.vx, 0.05, 1e-9);
}

TEST(GateSafetyPipeline, SlowdownAndApproachFeedIntoSmootherAndRespectGateCaps) {
  GateParams p;
  p.max_vx = 0.30;  // stricter than smoother's max_velocity.vx = 0.4
  p.max_wz = 0.50;
  p.max_vy = 0.0;
  auto safety = makeFullSafetyConfig();
  safety.smoother.max_velocity = {0.6, 0.2, 2.0};  // intentionally looser than GateParams
  GateNodeCore core(p, 0.5, safety);

  core.on_arm(0.0, true);
  double t = 0.05;
  // Ramp up to gate cap 0.30
  for (int i = 0; i < 10; ++i, t += 0.05) {
    core.on_status(t, 0);
    core.on_scan(t, makeScan({}));
    core.on_cmd(t, 0.5, 0.2, 0.8);
    auto k = core.tick(t);
    EXPECT_LE(k.cmd.vx, p.max_vx.value() + 1e-9);
    EXPECT_DOUBLE_EQ(k.cmd.vy, 0.0);
    EXPECT_LE(std::abs(k.cmd.wz), p.max_wz.value() + 1e-9);
  }

  // Obstacle enters slowdown zone (x=0.70m, outside stop x<=0.45, inside slowdown x<=0.90)
  // Gate-clamped cmd is (0.30, 0, 0.50) -> slowdown(0.5) targets (0.15, 0, 0.25)
  // Smoother decelerates smoothly (max_decel.vx = -2.0, dt = 0.05 -> step -0.10: 0.30 -> 0.20 -> 0.15)
  const auto slow_scan = makeScan({{0.70, -0.15}, {0.70, -0.05}, {0.70, 0.05}, {0.70, 0.15}});
  core.on_status(t, 0); core.on_scan(t, slow_scan); core.on_cmd(t, 0.5, 0.0, 0.8);
  auto ks1 = core.tick(t);
  EXPECT_EQ(ks1.reason, "ok");
  EXPECT_EQ(ks1.collision_reason, "collision_slow:slowdown");
  EXPECT_DOUBLE_EQ(ks1.speed_scale, 0.5);
  EXPECT_TRUE(ks1.smoothed);
  EXPECT_NEAR(ks1.cmd.vx, 0.20, 1e-9);

  t += 0.05;
  core.on_status(t, 0); core.on_scan(t, slow_scan); core.on_cmd(t, 0.5, 0.0, 0.8);
  auto ks2 = core.tick(t);
  EXPECT_NEAR(ks2.cmd.vx, 0.15, 1e-9);
  EXPECT_NEAR(ks2.cmd.wz, 0.30, 1e-9);

  t += 0.05;
  core.on_status(t, 0); core.on_scan(t, slow_scan); core.on_cmd(t, 0.5, 0.0, 0.8);
  auto ks3 = core.tick(t);
  EXPECT_NEAR(ks3.cmd.vx, 0.15, 1e-9);
  EXPECT_NEAR(ks3.cmd.wz, 0.25, 1e-9);
}

TEST(GateSafetyPipeline, LoadConfigFailsFastOnExecV1OrV2WithSafetyEnabled) {
  auto checkReject = [](const std::string& fname, const json& cfg) {
    GateParams p;
    double grace = 0.5;
    SafetyPipelineConfig safety;
    json exec_cfg;
    std::string err;
    const auto path = writeTempJson(fname, cfg);
    EXPECT_FALSE(loadGateConfig(path, p, grace, safety, exec_cfg, err)) << fname;
    EXPECT_NE(err.find("execution"), std::string::npos) << fname << ": " << err;
  };

  json base_exec_v1 = {
      {"stale_cmd_s", 0.5},
      {"execution", {{"robot_id", "r1"}}},
      {"velocity_smoother", {{"enabled", true}, {"max_accel", {0.5, 0.0, 1.0}}, {"max_decel", {-0.5, 0.0, -1.0}}}},
  };
  checkReject("v1_smoother.json", base_exec_v1);

  json base_exec_v2 = {
      {"stale_cmd_s", 0.5},
      {"execution", {{"protocol", "nav-exec/2"}}},
      {"collision_monitor", {{"enabled", true}, {"scan_timeout_s", 1.0}, {"zones", json::array()}}},
  };
  checkReject("v2_collision.json", base_exec_v2);
}

TEST(GateSafetyPipeline, LoadConfigParsesValidSafetyJsonAndRejectsInvalid) {
  json valid = {
      {"stale_cmd_s", 0.5},
      {"stale_status_s", 0.5},
      {"cancel_after_s", 2.0},
      {"max_vx", 0.3},
      {"max_wz", 0.8},
      {"collision_monitor", {
          {"enabled", true},
          {"scan_timeout_s", 1.0},
          {"min_range_m", 0.15},
          {"max_range_m", 8.0},
          {"self_filter", {{-0.2, -0.2}, {0.2, -0.2}, {0.2, 0.2}, {-0.2, 0.2}}},
          {"zones", {
              {{"name", "stop"}, {"action", "stop"}, {"shape", "polygon"},
               {"polygon", {{-0.4, -0.3}, {0.4, -0.3}, {0.4, 0.3}, {-0.4, 0.3}}}, {"min_points", 4}},
              {{"name", "slow"}, {"action", "slowdown"}, {"shape", "circle"},
               {"radius", 0.8}, {"min_points", 4}, {"slowdown_ratio", 0.5}},
              {{"name", "approach"}, {"action", "approach"}, {"shape", "polygon"},
               {"polygon", {{-0.3, -0.2}, {0.3, -0.2}, {0.3, 0.2}, {-0.3, 0.2}}},
               {"min_points", 4}, {"time_before_collision_s", 1.0}, {"simulation_time_step_s", 0.1}},
          }},
      }},
      {"velocity_smoother", {
          {"enabled", true},
          {"scale_velocities", true},
          {"max_velocity", {0.3, 0.0, 0.8}},
          {"min_velocity", {0.0, 0.0, -0.8}},
          {"max_accel", {0.5, 0.0, 1.5}},
          {"max_decel", {-0.8, 0.0, -2.0}},
          {"deadband_velocity", {0.02, 0.0, 0.02}},
      }},
  };

  GateParams p;
  double grace = 0.5;
  SafetyPipelineConfig safety;
  json exec_cfg;
  std::string err;
  ASSERT_TRUE(loadGateConfig(writeTempJson("valid_safety.json", valid), p, grace, safety, exec_cfg, err)) << err;
  EXPECT_TRUE(safety.collision.enabled);
  EXPECT_EQ(safety.collision.zones.size(), 3u);
  EXPECT_EQ(safety.collision.zones[1].shape, collision_monitor::ShapeType::Circle);
  EXPECT_DOUBLE_EQ(safety.collision.zones[1].radius, 0.8);
  EXPECT_TRUE(safety.smoother.enabled);
  EXPECT_TRUE(safety.smoother.scale_velocities);
  EXPECT_DOUBLE_EQ(safety.smoother.max_accel.vx, 0.5);
  EXPECT_DOUBLE_EQ(safety.smoother.max_decel.wz, -2.0);

  // Invalid smoother max_accel < 0 -> rejected
  json bad_smoother = valid;
  bad_smoother["velocity_smoother"]["max_accel"] = {-0.5, 0.0, 1.0};
  err.clear();
  EXPECT_FALSE(loadGateConfig(writeTempJson("bad_smoother.json", bad_smoother), p, grace, safety, exec_cfg, err));
  EXPECT_FALSE(err.empty());

  // Invalid collision zone slowdown_ratio = 1.5 -> rejected
  json bad_collision = valid;
  bad_collision["collision_monitor"]["zones"][1]["slowdown_ratio"] = 1.5;
  err.clear();
  EXPECT_FALSE(loadGateConfig(writeTempJson("bad_collision.json", bad_collision), p, grace, safety, exec_cfg, err));
  EXPECT_FALSE(err.empty());
}
