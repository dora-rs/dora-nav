// LoadParamFromYaml: same keys, types, defaults and derived values as Super-LIO's LoadParamFromRos.
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>

#include "lio/params.h"
#include "param_loader.h"

namespace {
std::string tmp_yaml(const std::string& body) {
  std::string p = ::testing::TempDir() + "super_lio_dora_params.yaml";
  std::ofstream(p) << "/**:\n  ros__parameters:\n" << body;
  return p;
}
}  // namespace

TEST(ParamLoader, TracerYaml) {
  LI2Sup::DoraParams extra;
  ASSERT_TRUE(LI2Sup::LoadParamFromYaml(std::string(SUPER_LIO_DORA_DIR) +
                                        "/../../../tests/golden/tracer_mini/super_lio_tracer.yaml", &extra));
  EXPECT_FLOAT_EQ(LI2Sup::g_blind2, 0.25f);
  EXPECT_FLOAT_EQ(LI2Sup::g_maxrange2, 3600.f);
  EXPECT_EQ(LI2Sup::g_filter_rate, 3);
  EXPECT_FALSE(LI2Sup::g_save_map);
  EXPECT_NEAR(LI2Sup::g_gravity_norm, 9.7946, 1e-6);
  EXPECT_EQ(LI2Sup::g_kf_max_iterations, 4);
  EXPECT_EQ(LI2Sup::g_pub_step, 1);
  EXPECT_NEAR(LI2Sup::g_odom_robo.t_.x(), 0.041, 1e-6);
  EXPECT_NEAR(LI2Sup::g_odom_robo.t_.y(), 0.023, 1e-6);
  EXPECT_NEAR(LI2Sup::g_odom_robo.t_.z(), 0.370, 1e-6);
  EXPECT_NEAR(LI2Sup::g_lidar_imu.t_.x(), -0.011, 1e-6);
  EXPECT_NEAR(LI2Sup::g_lidar_imu.t_.z(), 0.04412, 1e-6);
  EXPECT_EQ(extra.global_frame, "odom");
  EXPECT_EQ(extra.robot_frame, "base_footprint");
}

TEST(ParamLoader, MissingKeyUsesRosDefault) {
  ASSERT_TRUE(LI2Sup::LoadParamFromYaml(tmp_yaml("    lio.sensor.blind: 1.0\n")));
  EXPECT_FLOAT_EQ(LI2Sup::g_blind2, 1.f);
  EXPECT_FLOAT_EQ(LI2Sup::g_maxrange2, 10000.f);      // LoadParamFromRos default maxrange 100.0
  EXPECT_EQ(LI2Sup::g_filter_rate, 1);
  EXPECT_FALSE(LI2Sup::g_save_map);
  EXPECT_NEAR(LI2Sup::g_gravity_norm, 9.81, 1e-6);
  EXPECT_EQ(LI2Sup::g_pub_step, 0);
  EXPECT_NEAR(LI2Sup::g_odom_robo.t_.norm(), 0.0, 1e-9);
}

TEST(ParamLoader, NestedKeysAccepted) {        // ROS also accepts nested maps instead of dotted keys
  ASSERT_TRUE(LI2Sup::LoadParamFromYaml(tmp_yaml("    lio:\n      sensor:\n        blind: 2.0\n")));
  EXPECT_FLOAT_EQ(LI2Sup::g_blind2, 4.f);
}

TEST(ParamLoader, MissingFileFails) {
  EXPECT_FALSE(LI2Sup::LoadParamFromYaml("/nonexistent/super_lio.yaml"));
}
