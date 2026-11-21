// hdl_localization_dora pose JSON (Plan 7 M2 task 2): the pose carries the correction status and NDT fitness so that
// consumers (pose_fuser, loc_trust) can tell a scan-matched pose from a UKF-only prediction.
#include <gtest/gtest.h>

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
