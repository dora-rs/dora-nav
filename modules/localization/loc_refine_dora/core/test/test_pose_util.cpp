// Plan 5c Task 6 fix: a solve takes ~4.4 s; the pose it finds is where the robot was when the scan was taken.
// carry_forward moves it to "now" with Super-LIO's odom motion since then (the robot may be driven meanwhile).
#include <gtest/gtest.h>
#include <cmath>
#include "superlio_loc_refine/pose_util.hpp"

using namespace superlio_loc_refine;

static Eigen::Isometry3d P(double x, double y, double yaw) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << x, y, 0;
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}

TEST(PoseUtil, no_motion_keeps_pose) {
  const auto r = carry_forward(P(2, 1, 0.5), P(-3, 4, 1.0), P(-3, 4, 1.0));
  EXPECT_NEAR(r.translation().x(), 2, 1e-9); EXPECT_NEAR(r.translation().y(), 1, 1e-9);
  EXPECT_NEAR(yaw_of(r), 0.5, 1e-9);
}

TEST(PoseUtil, forward_motion_in_robot_frame) {
  // at scan time the robot was at (2,1) facing +90 deg in map; odom frame is rotated arbitrarily (odom yaw 0.3);
  // it then drove 0.5 m straight ahead and turned +30 deg -> now (2, 1.5) facing 120 deg in map
  const auto scan_odom = P(5, -2, 0.3);
  const auto now_odom = scan_odom * P(0.5, 0, M_PI / 6);
  const auto r = carry_forward(P(2, 1, M_PI / 2), scan_odom, now_odom);
  EXPECT_NEAR(r.translation().x(), 2.0, 1e-9);
  EXPECT_NEAR(r.translation().y(), 1.5, 1e-9);
  EXPECT_NEAR(yaw_of(r), M_PI / 2 + M_PI / 6, 1e-9);
}

// final review M2: carrying a result forward is only trusted for a plausible odom motion (a Super-LIO restart during
// the solve resets the odom frame and would produce an arbitrary "motion")
TEST(PoseUtil, plausible_motion) {
  const auto a = P(5, -2, 0.3);
  EXPECT_TRUE(plausible_motion(a, a * P(0.4, 0.1, 0.5), 1.0, 90.0));
  EXPECT_FALSE(plausible_motion(a, a * P(1.5, 0, 0), 1.0, 90.0));
  EXPECT_FALSE(plausible_motion(a, a * P(0, 0, 2.0), 1.0, 90.0));     // 115 deg
}
