// LoadParamFromYaml: same keys, types, defaults and derived values as Super-LIO's LoadParamFromRos.
#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <unistd.h>

#include "lio/params.h"
#include "param_loader.h"

namespace {
// A parameter file of its own (ctest -j runs the tests as parallel processes): mkstemps picks a name no other process
// holds. The files go when the process that made them exits (not a forked child).
std::string tmp_yaml(const std::string& body) {
  struct Files {
    pid_t owner = getpid();
    std::vector<std::string> paths;
    ~Files() {
      if (getpid() == owner)
        for (const auto& p : paths) std::remove(p.c_str());
    }
  };
  static Files files;
  std::string p = ::testing::TempDir();
  if (p.empty() || p.back() != '/') p += '/';  // TEST_TMPDIR comes as set
  p += "super_lio_dora_params_XXXXXX.yaml";
  const int fd = mkstemps(&p[0], 5);  // 5: ".yaml"
  if (fd < 0) {
    ADD_FAILURE() << "cannot create " << p;
    return p;
  }
  close(fd);
  files.paths.push_back(p);
  std::ofstream out(p);
  out << "/**:\n  ros__parameters:\n" << body;
  if (!out.flush()) ADD_FAILURE() << "cannot write " << p;
  return p;
}
}  // namespace

// ctest runs each test in its own process and, with -j, at the same time: tests that wrote one shared temp file read
// each other's parameters (Xavier P5, ctest -j6). Two files written here stand for two such tests.
TEST(ParamLoader, TempYamlFilesAreNotShared) {
  const std::string first = tmp_yaml("    lio.sensor.blind: 1.0\n");
  const std::string second = tmp_yaml("    lio.sensor.blind: 2.0\n");
  EXPECT_NE(first, second);
  std::ifstream in(first);
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  EXPECT_NE(text.find("blind: 1.0"), std::string::npos) << text;
}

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
  EXPECT_EQ(extra.point_format, "MID360");     // no lio.dora.point_format in the Tracer file: the MID360 default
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

// B3 (plan 4 wrap-up): the declared point format (tools/profile renders the lidar driver's point_format)
TEST(ParamLoader, PointFormatDeclared) {
  LI2Sup::DoraParams extra;
  ASSERT_TRUE(LI2Sup::LoadParamFromYaml(tmp_yaml("    lio.dora.point_format: XYZITRR\n"), &extra));
  EXPECT_EQ(extra.point_format, "XYZITRR");
  ASSERT_TRUE(LI2Sup::LoadParamFromYaml(tmp_yaml("    lio.dora.point_format: MID360\n"), &extra));
  EXPECT_EQ(extra.point_format, "MID360");
}

TEST(ParamLoader, PointFormatUnsupportedFails) {   // XYZI has no per-point time; anything else is a typo
  EXPECT_FALSE(LI2Sup::LoadParamFromYaml(tmp_yaml("    lio.dora.point_format: XYZI\n")));
  EXPECT_FALSE(LI2Sup::LoadParamFromYaml(tmp_yaml("    lio.dora.point_format: mid360\n")));
}
