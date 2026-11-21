// DataWrapper: the ROS-free stand-in for Super-LIO's ROSWrapper (buffers, sync_measure, pub_odom).
#include <gtest/gtest.h>

#include "data_wrapper.h"

using LI2Sup::DataWrapper;

namespace {
LI2Sup::LidarData lidar(double start, double end) {
  LI2Sup::LidarData d;
  d.start_time = start; d.end_time = end;
  d.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());
  d.pc->emplace_back(1.f, 0.f, 0.f, 1.f, end - start);
  return d;
}
LI2Sup::IMUData imu(double t) { LI2Sup::IMUData d; d.secs = t; d.acc = BASIC::V3(0, 0, 1); return d; }
}  // namespace

TEST(DataWrapper, SyncWaitsForImuPastLidarEnd) {
  DataWrapper w; LI2Sup::MeasureGroup m;
  w.push_lidar(lidar(10.0, 10.1));
  w.push_imu(imu(10.0)); w.push_imu(imu(10.05));
  EXPECT_FALSE(w.sync_measure(m));                     // IMU has not passed the lidar end time yet
  w.push_imu(imu(10.12));
  ASSERT_TRUE(w.sync_measure(m));
  ASSERT_EQ(m.imu.size(), 2u);                         // 10.0 and 10.05 (<= 10.1); 10.12 stays buffered
  EXPECT_DOUBLE_EQ(m.imu.back().secs, 10.05);
  EXPECT_DOUBLE_EQ(m.lidar.end_time, 10.1);
  EXPECT_EQ(w.imu_buffer_size(), 1u);
  EXPECT_EQ(w.lidar_buffer_size(), 0u);
}

TEST(DataWrapper, LidarWithoutImuWaits) {
  DataWrapper w; LI2Sup::MeasureGroup m;
  w.push_lidar(lidar(10.0, 10.1));
  EXPECT_FALSE(w.sync_measure(m));
  EXPECT_FALSE(w.sync_measure(m));
  w.push_imu(imu(10.0)); w.push_imu(imu(10.2));
  EXPECT_TRUE(w.sync_measure(m));
}

TEST(DataWrapper, ImuLoopBackClearsBuffer) {
  DataWrapper w;
  w.push_imu(imu(10.0)); w.push_imu(imu(10.005));
  EXPECT_EQ(w.imu_buffer_size(), 2u);
  w.push_imu(imu(9.0));                                // time went backwards (bag loop / driver restart)
  EXPECT_EQ(w.imu_buffer_size(), 1u);
}

TEST(DataWrapper, StaleLidarDropped) {
  DataWrapper w; LI2Sup::MeasureGroup m;
  w.push_lidar(lidar(10.0, 10.1)); w.push_imu(imu(10.0)); w.push_imu(imu(10.15));
  ASSERT_TRUE(w.sync_measure(m));
  w.push_lidar(lidar(9.95, 10.05)); w.push_imu(imu(10.2));
  EXPECT_FALSE(w.sync_measure(m));                     // ends before the last processed frame -> dropped
  EXPECT_EQ(w.lidar_buffer_size(), 0u);
}

TEST(DataWrapper, PubOdomAppliesOdomRobo) {
  const BASIC::M3 I3 = BASIC::M3::Identity();
  LI2Sup::g_odom_robo = BASIC::SE3(I3, BASIC::V3(0.041, 0.023, 0.370));
  DataWrapper w; Eigen::Vector3d got_p; double got_t = -1;
  w.on_odom = [&](double t, const Eigen::Vector3d& p, const Eigen::Quaterniond&, const Eigen::Vector3d&) {
    got_t = t; got_p = p; };
  LI2Sup::NavState s(5.0);                             // IMU at the odom origin, identity rotation
  w.pub_odom(s);
  EXPECT_DOUBLE_EQ(got_t, 5.0);
  EXPECT_NEAR(got_p.x(), -0.041, 1e-6); EXPECT_NEAR(got_p.y(), -0.023, 1e-6); EXPECT_NEAR(got_p.z(), -0.370, 1e-6);
}
