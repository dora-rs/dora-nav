#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <nlohmann/json.hpp>
#include <string>

#include "message.h"

namespace {
using Json = nlohmann::json;
constexpr double pi = 3.14159265358979323846;

Json request(std::initializer_list<timing::XY> path) {
  Json poses = Json::array();
  for (auto p : path) poses.push_back({{"x", p.x}, {"y", p.y}});
  return {{"version", "Path v1"},
          {"header", {{"timestamp", 1.25}, {"seq", 7}, {"frame_id", "map"}}},
          {"goal_id", "right-angle"},
          {"poses", poses},
          {"error", false}};
}

Json points(const Json& input) {
  const auto reply = timing::process(timing::load(TIMING_CONFIG), input.dump());
  const auto status = Json::parse(reply.status);
  EXPECT_EQ(status.at("success"), true);
  EXPECT_EQ(status.at("reason"), "ok");
  if (reply.trajectory.empty()) return Json::array();
  const auto trajectory = Json::parse(reply.trajectory);
  EXPECT_EQ(status.at("output_points"), trajectory.at("points").size());
  return trajectory.at("points");
}

void rejected(const timing::Reply& reply, const std::string& reason) {
  const auto status = Json::parse(reply.status);
  EXPECT_EQ(status.at("success"), false);
  EXPECT_EQ(status.at("output_points"), 0);
  EXPECT_EQ(status.at("reason"), reason);
  EXPECT_TRUE(reply.trajectory.empty());
}

TEST(TimeParameterization, TranslatedRightAngle) {
  auto corner = [](double d, double y) {
    return request({{d, d}, {d + 0.03125, d + 0.0625}, {d - 0.09375, d + y}});
  };
  const auto a = points(corner(0, 0.125));
  const auto b = points(corner(100000, 0.125));
  ASSERT_EQ(a.size(), 6u);
  ASSERT_EQ(b.size(), a.size());
  EXPECT_NEAR(a[2].at("yaw_rad").get<double>(), std::atan2(2., 1.) + pi / 4,
              1e-12);
  EXPECT_GT(a[2].at("curvature_inv_m").get<double>(), 0);
  for (std::size_t i = 0; i < a.size(); ++i) {
    SCOPED_TRACE(i);
    if (i != 2) EXPECT_EQ(b[i].at("curvature_inv_m"), 0);
    for (const std::string key : {"x", "y", "s_m", "yaw_rad", "curvature_inv_m",
                                  "v_mps", "a_mps2", "time_from_start_s"}) {
      SCOPED_TRACE(key);
      const double x = a[i].at(key).get<double>();
      const double y = b[i].at(key).get<double>() -
                       ((key == "x" || key == "y") ? 100000 : 0);
      EXPECT_NEAR(x, y, 1e-9 + 1e-9 * std::max(std::abs(x), std::abs(y)));
    }
  }
}

TEST(TimeParameterization, RejectsSharpTurns) {
  const auto config = timing::load(TIMING_CONFIG);
  for (double d : {0., 100000.}) {
    const auto path =
        request({{d, d}, {d + 0.03125, d + 0.0625}, {d - 0.09375, d + 0.124}});
    rejected(timing::process(config, path.dump()), "sharp_turn");
  }
  rejected(timing::process(config, request({{0, 0}, {1, 0}, {0, 0}}).dump()),
           "sharp_turn");
}

TEST(TimeParameterization, SignedTurnsAndShortEdges) {
  const auto right = points(request({{0, 0}, {.04, 0}, {.04, 0}, {.04, -.04}}));
  ASSERT_EQ(right.size(), 3u);
  EXPECT_NEAR(right[1].at("yaw_rad").get<double>(), -pi / 4, 1e-12);
  EXPECT_NEAR(right[1].at("curvature_inv_m").get<double>(), -pi / .08, 1e-10);
  const auto wrap = points(request({{.04, 0}, {0, .001}, {-.04, 0}}));
  ASSERT_EQ(wrap.size(), 3u);
  EXPECT_NEAR(std::abs(wrap[1].at("yaw_rad").get<double>()), pi, 1e-12);
  EXPECT_GT(wrap[1].at("curvature_inv_m").get<double>(), 0);
  const auto line = points(request({{0, 0}, {.002, 0}}));
  ASSERT_EQ(line.size(), 3u);
  EXPECT_EQ(line[0].at("v_mps"), 0);
  EXPECT_GT(line[1].at("v_mps").get<double>(), 0);
  EXPECT_EQ(line[2].at("v_mps"), 0);
}

TEST(TimeParameterization, IndependentLimitsAndStops) {
  for (auto limits :
       {timing::Limits{1, .5, .4, 1, .5}, timing::Limits{.5, .5, .4, 1, .5},
        timing::Limits{1, .25, .4, 1, .5}, timing::Limits{1, .5, .2, 1, .5}}) {
    auto config = timing::load(TIMING_CONFIG);
    config.limits = limits;
    const auto p = timing::plan({{0, 0}, {8, 0}}, config);
    ASSERT_GE(p.size(), 3u);
    EXPECT_EQ(p.front().v, 0);
    EXPECT_EQ(p.back().v, 0);
    EXPECT_EQ(p.front().t, 0);
    EXPECT_NEAR(p.back().s, 8, 1e-10);
    double speed = 0, accel = 0, decel = 0;
    for (std::size_t i = 0; i < p.size(); ++i) {
      SCOPED_TRACE(i);
      const auto& a = p[i];
      for (double x :
           {a.pos.x, a.pos.y, a.s, a.t, a.v, a.a, a.yaw, a.curvature})
        ASSERT_TRUE(std::isfinite(x));
      EXPECT_GE(a.v, 0);
      EXPECT_LE(a.v, limits.v + 1e-9);
      speed = std::max(speed, a.v);
      if (i + 1 == p.size()) break;
      const auto& b = p[i + 1];
      const double dt = b.t - a.t;
      ASSERT_GT(dt, 0);
      const double rate = (b.v - a.v) / dt;
      EXPECT_GE(rate, -limits.decel - 1e-9);
      EXPECT_LE(rate, limits.accel + 1e-9);
      EXPECT_NEAR(a.a, rate, 1e-9);
      EXPECT_NEAR(b.s - a.s, (a.v + b.v) * dt / 2, 1e-9);
      accel = std::max(accel, rate);
      decel = std::max(decel, -rate);
    }
    EXPECT_NEAR(speed, limits.v, 1e-9);
    EXPECT_NEAR(accel, limits.accel, 1e-9);
    EXPECT_NEAR(decel, limits.decel, 1e-9);
  }
}

TEST(TimeParameterization, RecoversWithNewIdentity) {
  const auto config = timing::load(TIMING_CONFIG);
  auto input = request({{0, 0}, {2, 0}});
  const auto first = timing::process(config, input.dump());
  ASSERT_EQ(Json::parse(first.status).at("success"), true);
  ASSERT_FALSE(first.trajectory.empty());
  rejected(timing::process(config, "{"), "parse");
  rejected(timing::process(config, request({{0, 0}, {0, 0}}).dump()),
           "degenerate");
  input["goal_id"] = "next";
  input["header"]["seq"] = 9;
  input["execution"] = {
      {"robot_id", "r"},
      {"resource", "base"},
      {"task_id", "job"},
      {"backend_goal_id", "next"},
      {"backend_instance", "demo"},
      {"boot_id", "boot"},
      {"control_epoch", "1"},
      {"hard_deadline_ns", "42"},
      {"limits", {{"linear_speed_m_s", .6}, {"angular_speed_rad_s", .7}}}};
  const auto reply = timing::process(config, input.dump());
  const auto status = Json::parse(reply.status);
  ASSERT_EQ(status.at("success"), true);
  EXPECT_EQ(status.at("reason"), "ok");
  const auto trajectory = Json::parse(reply.trajectory);
  EXPECT_EQ(status.at("seq"), 9);
  EXPECT_EQ(trajectory.at("header"), input.at("header"));
  for (auto key : {"goal_id", "execution"}) {
    EXPECT_EQ(status.at(key), input.at(key));
    EXPECT_EQ(trajectory.at(key), input.at(key));
  }
}
}  // namespace
