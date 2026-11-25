// hdl_localization_dora pose JSON (Plan 7 M2 task 2): the pose carries the correction status and NDT fitness so that
// consumers (pose_fuser, loc_trust) can tell a scan-matched pose from a UKF-only prediction.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "../src/json_serialization.h"

using hdl_localization::JsonSerializer;

TEST(PoseJson, CarriesStatusAndFitness) {
  const auto j = JsonSerializer::poseToJson(Eigen::Matrix4f::Identity(), 12.5, 7u, "SKIP_FITNESS", 3.25);
  EXPECT_EQ(j["status"], "SKIP_FITNESS");
  EXPECT_DOUBLE_EQ(j["fitness"].get<double>(), 3.25);
  EXPECT_DOUBLE_EQ(j["header"]["timestamp"].get<double>(), 12.5);
  EXPECT_EQ(j["header"]["seq"].get<uint32_t>(), 7u);
  EXPECT_EQ(j["header"]["frame_id"], "map");
  EXPECT_FLOAT_EQ(j["pose"]["orientation"]["w"].get<float>(), 1.f);
}

// --- Plan 7 M3 task 3: initialpose input, pose standard deviations ---
TEST(PoseJson, InitialPoseParses) {
  double t = 0; Eigen::Matrix4f T;
  const auto ok = nlohmann::json::parse(R"({"header":{"timestamp":12.5,"frame_id":"map"},
      "pose":{"position":{"x":1,"y":2,"z":0},"orientation":{"x":0,"y":0,"z":0.70710678,"w":0.70710678}}})");
  ASSERT_TRUE(JsonSerializer::initialPoseFromJson(ok, t, T));
  EXPECT_DOUBLE_EQ(t, 12.5);
  EXPECT_NEAR(T(0, 3), 1.0, 1e-6); EXPECT_NEAR(T(1, 3), 2.0, 1e-6); EXPECT_NEAR(T(1, 0), 1.0, 1e-5);   // yaw 90 deg
  const auto no_stamp = nlohmann::json::parse(R"({"header":{},"pose":{"position":{"x":1,"y":2,"z":0},
      "orientation":{"x":0,"y":0,"z":0,"w":1}}})");
  EXPECT_FALSE(JsonSerializer::initialPoseFromJson(no_stamp, t, T));
}

TEST(PoseJson, InitialPoseToLidarPose) {   // lidar pose = base pose * lidar_to_base^-1 (Tracer: lidar 0.03 ahead, 0.414 up)
  Eigen::Matrix4f base = Eigen::Matrix4f::Identity();
  base.block<3, 3>(0, 0) = Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  base(0, 3) = 1; base(1, 3) = 2;
  Eigen::Matrix4f l2b = Eigen::Matrix4f::Identity(); l2b(0, 3) = -0.03f; l2b(2, 3) = -0.414f;
  const Eigen::Matrix4f lidar = JsonSerializer::baseToLidarPose(base, l2b);
  EXPECT_NEAR(lidar(0, 3), 1.0, 1e-5); EXPECT_NEAR(lidar(1, 3), 2.03, 1e-5); EXPECT_NEAR(lidar(2, 3), 0.414, 1e-5);
}

TEST(PoseJson, YawStdFromQuatCov) {   // yaw = 2 atan2(qz, qw): first-order propagation
  EXPECT_NEAR(JsonSerializer::yawStdFromQuatCov(1.f, 0.f, 0.f, 1e-4f, 0.f), 0.02, 1e-6);
  const float h = std::sqrt(0.5f);
  EXPECT_NEAR(JsonSerializer::yawStdFromQuatCov(h, h, 1e-4f, 1e-4f, 0.f), 0.02, 1e-6);
}

TEST(PoseJson, NonFiniteFitnessOmitted) {   // hdl sets fitness to inf on NOT_CONVERGED; null broke strict consumers
  const auto j = JsonSerializer::poseToJson(Eigen::Matrix4f::Identity(), 1.0, 1u, "NOT_CONVERGED",
                                            std::numeric_limits<double>::infinity());
  EXPECT_FALSE(j.contains("fitness"));
  EXPECT_EQ(j["status"], "NOT_CONVERGED");
}

TEST(PoseJson, CarriesStd) {
  const auto j = JsonSerializer::poseToJson(Eigen::Matrix4f::Identity(), 1.0, 1u, "CORRECTED", 0.01, 0.034, 1.5);
  EXPECT_DOUBLE_EQ(j["std_xy"].get<double>(), 0.034);
  EXPECT_DOUBLE_EQ(j["std_yaw_deg"].get<double>(), 1.5);
  EXPECT_DOUBLE_EQ(j["fitness"].get<double>(), 0.01);
}

// --- robot profile: IMU acceleration unit (g by default, m/s^2 for a driver that already outputs it) ---
namespace {
nlohmann::json imuJson() {
  return nlohmann::json::parse(R"({"header":{"timestamp":1.5},"linear_acceleration":{"x":0.0,"y":0.0,"z":1.0},
      "angular_velocity":{"x":0.1,"y":0.2,"z":0.3}})");
}
}  // namespace

TEST(ImuJson, ImuAccelScaleDefaultIsG) {
  double t = 0; Eigen::Vector3f acc, gyro;
  ASSERT_TRUE(JsonSerializer::jsonToImu(imuJson(), t, acc, gyro));
  EXPECT_FLOAT_EQ(acc.z(), 9.80665f);
  EXPECT_FLOAT_EQ(gyro.z(), 0.3f);
}

TEST(ImuJson, ImuAccelScaleMps2) {
  double t = 0; Eigen::Vector3f acc, gyro;
  ASSERT_TRUE(JsonSerializer::jsonToImu(imuJson(), t, acc, gyro, 1.0));
  EXPECT_FLOAT_EQ(acc.z(), 1.0f);
}
