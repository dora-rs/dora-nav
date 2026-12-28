// hdl_localization_dora config: scan_matching.time_offset (Plan 7 M2 out-of-sample fix). A non-deskewed 100 ms scan
// stamped at its start is matched at about mid-scan; without the offset map->odom yaw lags by yaw_rate x ~50 ms.
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>

#include "../src/config_manager.h"

namespace {
std::string writeConfig(const std::string& body) {
  const std::string p = std::string(::testing::TempDir()) + "hdl_cfg_" +
                        ::testing::UnitTest::GetInstance()->current_test_info()->name() + ".json";
  std::ofstream(p) << body;
  return p;
}
}  // namespace

TEST(ConfigManager, ScanTimeOffsetDefaultsToZero) {
  auto& c = hdl_localization::ConfigManager::getInstance();   // singleton; each test loads its own file
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {"downsample_resolution": 0.2}})")));
  EXPECT_DOUBLE_EQ(c.getScanMatchingTimeOffset(), 0.0);
}

TEST(ConfigManager, ScanTimeOffsetRead) {
  auto& c = hdl_localization::ConfigManager::getInstance();   // singleton; each test loads its own file
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {"time_offset": 0.05}})")));
  EXPECT_DOUBLE_EQ(c.getScanMatchingTimeOffset(), 0.05);
}

TEST(ConfigManager, WaitForInitialPoseDefaultsFalse) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {}})")));
  EXPECT_FALSE(c.waitForInitialPose());
}

TEST(ConfigManager, WaitForInitialPoseRead) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"wait_for_initialpose": true})")));
  EXPECT_TRUE(c.waitForInitialPose());
}

// Plan 7 M5: the live driver emits one point format; the Tracer chain uses MID360 (super_lio_dora needs it).
TEST(ConfigManager, ScanInputFormatDefaultsToXyzi) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {}})")));
  EXPECT_EQ(c.getScanInputFormat(), "XYZI");
}

TEST(ConfigManager, ScanInputFormatRead) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {"input_format": "MID360"}})")));
  EXPECT_EQ(c.getScanInputFormat(), "MID360");
}

// --- robot profile: imu.acceleration_unit ---
TEST(ConfigManager, AccelerationUnitDefaultsToG) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"imu": {"enabled": true}})")));
  EXPECT_DOUBLE_EQ(c.imuAccelerationScale(), 9.80665);
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({})")));
  EXPECT_DOUBLE_EQ(c.imuAccelerationScale(), 9.80665);
}

TEST(ConfigManager, AccelerationUnitMps2) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"imu": {"acceleration_unit": "mps2"}})")));
  EXPECT_DOUBLE_EQ(c.imuAccelerationScale(), 1.0);
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"imu": {"acceleration_unit": "g"}})")));
  EXPECT_DOUBLE_EQ(c.imuAccelerationScale(), 9.80665);
}

TEST(ConfigManager, AccelerationUnitUnknownIsError) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"imu": {"acceleration_unit": "furlongs"}})")));
  EXPECT_THROW(c.imuAccelerationScale(), std::runtime_error);
}

TEST(ConfigManager, InputFormatXyzitrrAccepted) {   // Hunter SE plan 1, Task 1.6
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {"input_format": "XYZITRR"}})")));
  EXPECT_EQ(c.getScanInputFormat(), "XYZITRR");
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {"input_format": "MID360"}})")));
  EXPECT_EQ(c.getScanInputFormat(), "MID360");
}

TEST(ConfigManager, InputFormatUnknownThrows) {   // an unknown name is an error, not a silent XYZI
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"scan_matching": {"input_format": "XYZ"}})")));
  EXPECT_THROW(c.getScanInputFormat(), std::runtime_error);
}

TEST(ConfigManager, StatusContract) {
  auto& c = hdl_localization::ConfigManager::getInstance();
  ASSERT_TRUE(c.loadFromFile(writeConfig("{}")));
  EXPECT_FALSE(c.shouldPublishStatus());
  EXPECT_EQ(c.lockLossStreak(), 5);
  EXPECT_EQ(c.getNdtMaxFitnessScore(), 2.);
  for (auto v : {"true","0","-1","1.1","null","[]","\"1\"","2147483648","18446744073709551615"}) {
    ASSERT_TRUE(c.loadFromFile(writeConfig(std::string("{\"ndt\":{\"lock_loss_streak\":")+v+"}}")));
    EXPECT_THROW(c.lockLossStreak(), std::invalid_argument);
  }
  for (auto v : {"true","-1","null","[]","\"2\""}) {
    ASSERT_TRUE(c.loadFromFile(writeConfig(std::string("{\"ndt\":{\"max_fitness_score\":")+v+"}}")));
    EXPECT_THROW(c.getNdtMaxFitnessScore(), std::invalid_argument);
  }
  for (auto v : {"1","null","\"true\"","true,\"pose_topic\":\"status\"",
                 "true,\"publish_aligned_points\":true,\"aligned_points_topic\":\"status\""}) {
    ASSERT_TRUE(c.loadFromFile(writeConfig(std::string("{\"output\":{\"publish_status\":")+v+"}}")));
    EXPECT_THROW(c.shouldPublishStatus(), std::invalid_argument);
  }
  ASSERT_TRUE(c.loadFromFile(writeConfig(R"({"output":{"publish_status":true},"ndt":{"lock_loss_streak":2147483647,"max_fitness_score":0}})")));
  EXPECT_TRUE(c.shouldPublishStatus());
  EXPECT_EQ(c.lockLossStreak(), INT_MAX);
  EXPECT_EQ(c.getNdtMaxFitnessScore(), 0.);
}
