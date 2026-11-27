// HWT9073 register scaling, the IMU JSON and the node config (Hunter SE plan 1, Task 1.4).
#include <gtest/gtest.h>

#include <cmath>
#include <nlohmann/json.hpp>

#include "wit_hwt9073.h"

TEST(Wit, Scaling) {
  // WIT standard registers 0x34..0x39: AX AY AZ (raw / 32768 * 16 g), GX GY GZ (raw / 32768 * 2000 deg/s)
  const auto s = wit::fromRegisters({2048, -2048, 0, 0, 0, 1638}, 12.5);
  EXPECT_DOUBLE_EQ(s.t, 12.5);
  EXPECT_NEAR(s.acc[0], 1.0, 1e-9);
  EXPECT_NEAR(s.acc[1], -1.0, 1e-9);
  EXPECT_NEAR(s.acc[2], 0.0, 1e-9);
  EXPECT_NEAR(s.gyr[0], 0.0, 1e-9);
  EXPECT_NEAR(s.gyr[2], 1638.0 / 32768.0 * 2000.0 * M_PI / 180.0, 1e-9);   // rad/s
  EXPECT_NEAR(s.gyr[2], 1.7450, 1e-3);
}

TEST(Wit, ImuJsonMatchesLivoxKeys) {  // the keys super_lio's parseImuJson and hdl read (livox lddc_dora.cpp:241)
  const auto j = nlohmann::json::parse(wit::imuToJson(wit::fromRegisters({2048, 0, 0, 0, 0, 1638}, 100.25), 7, "imu"));
  EXPECT_DOUBLE_EQ(j.at("header").at("timestamp").get<double>(), 100.25);
  EXPECT_EQ(j.at("header").at("seq").get<uint64_t>(), 7u);
  EXPECT_EQ(j.at("header").at("frame_id").get<std::string>(), "imu");
  EXPECT_NEAR(j.at("linear_acceleration").at("x").get<double>(), 1.0, 1e-9);
  EXPECT_NEAR(j.at("angular_velocity").at("z").get<double>(), 1.7450, 1e-3);
  EXPECT_TRUE(j.at("angular_velocity").contains("y"));
}

TEST(Wit, ConfigNeedsPort) {
  EXPECT_THROW(wit::loadConfig(nlohmann::json::parse(R"({"port": null, "baud": 115200})")), std::runtime_error);
  EXPECT_THROW(wit::loadConfig(nlohmann::json::parse(R"({"baud": 115200})")), std::runtime_error);
  const auto c = wit::loadConfig(nlohmann::json::parse(
      R"({"port": "/dev/serial/by-id/x", "baud": 115200, "slave_id": 80, "timeout_ms": 8, "frame_id": "imu"})"));
  EXPECT_EQ(c.port, "/dev/serial/by-id/x");
  EXPECT_EQ(c.baud, 115200);
  EXPECT_EQ(c.slave_id, 80);
  EXPECT_EQ(c.timeout_ms, 8);
  EXPECT_EQ(c.frame_id, "imu");
}

TEST(Wit, ConfigRejectsUnsupportedBaud) {
  EXPECT_THROW(wit::loadConfig(nlohmann::json::parse(R"({"port": "/dev/x", "baud": 12345})")), std::runtime_error);
}
