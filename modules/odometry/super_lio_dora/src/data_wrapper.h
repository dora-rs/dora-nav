// super_lio_dora: ROS-free stand-in for Super-LIO's ROSWrapper. The vendored core (core/super_lio) only calls
// setESKF, sync_measure, pub_odom and pub_cloud_world; everything ROS-specific stays out of the core.
#ifndef SUPER_LIO_DORA_DATA_WRAPPER_H_
#define SUPER_LIO_DORA_DATA_WRAPPER_H_

#include <deque>
#include <functional>
#include <memory>
#include <tuple>
#include <vector>

#include <pcl/io/pcd_io.h>   // OctVoxMap.hpp uses pcl::io without including it
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// The non-ROS includes ROSWrapper.h provided: the core relies on them transitively (e.g. GREEN/RESET from basic/logs.h).
#include "OctVoxMap/OctVoxMap.hpp"
#include "basic/Manifold.h"
#include "basic/alias.h"
#include "basic/logs.h"
#include "common/ds.h"
#include "lio/ESKF.h"
#include "lio/params.h"

namespace LI2Sup {

class DataWrapper {
 public:
  using Ptr = std::shared_ptr<DataWrapper>;

  // --- inputs (from the dora node) ---
  // Mirrors ROSWrapper::imuHandler, except that an IMU sample older than the last one (bag loop, driver restart)
  // clears all buffers and timestamps (ROSWrapper::clear) and raises the reset flag: ROS only cleared the IMU buffer,
  // so every later lidar frame was dropped as older than the last one and odom went silent.
  // Once the ESKF is set, each sample is propagated and the robot state is reported through on_imu_odom.
  void push_imu(const IMUData& d);
  void push_lidar(const LidarData& d) { lidar_buffer_.push_back(d); }

  // --- what the vendored core calls (same names as ROSWrapper) ---
  bool sync_measure(MeasureGroup& meas);   // line-for-line ROSWrapper::sync_measure
  void setESKF(ESKF::Ptr& eskf) { eskf_ = eskf; }
  void pub_odom(const NavState& state);    // base pose via g_odom_robo, body-frame velocity (ROSWrapper::pub_odom)
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);

  // --- outputs (set by the dora node; not called when empty) ---
  // stamp, base_footprint position / orientation in odom, linear velocity in the base frame
  std::function<void(double, const Eigen::Vector3d&, const Eigen::Quaterniond&, const Eigen::Vector3d&)> on_odom;
  // IMU-rate robot state from ESKF::Predict: stamp, robot pose (state_robot), body-frame linear / angular velocity
  std::function<void(double, const DynamicState&, const Eigen::Vector3d&, const Eigen::Vector3d&)> on_imu_odom;
  std::function<void(const BASIC::CloudPtr&, double)> on_cloud_world;
  // the same undistorted scan in the robot frame (lio.ros.robot_frame) with the odom stamp; needs a pub_odom first
  std::function<void(const BASIC::CloudPtr&, double)> on_cloud_body;

  // true once after an IMU loop back: the core's state (ESKF time, map, kf_init statics) belongs to the old clock,
  // so the node restarts Super-LIO
  bool consume_reset() { const bool r = reset_; reset_ = false; return r; }
  void clear();   // ROSWrapper::clear

  size_t imu_buffer_size() const { return imu_buffer_.size(); }
  size_t lidar_buffer_size() const { return lidar_buffer_.size(); }

 private:
  std::deque<IMUData> imu_buffer_;
  std::deque<LidarData> lidar_buffer_;
  bool lidar_pushed_ = false;
  double last_timestamp_imu_ = -1.0;
  double last_timestamp_lidar_ = -1.0;
  ESKF::Ptr eskf_{nullptr};
  bool reset_ = false;
  bool have_robot_ = false;   // robot pose of the last pub_odom (for on_cloud_body)
  BASIC::M3 robot_R_ = BASIC::M3::Identity();
  BASIC::V3 robot_t_ = BASIC::V3::Zero();
};

// ESKF::Predict fills only time, R and p of the robot state ("todo: v, w, a"); the velocities come from the IMU state:
// v_body = robo_R^T * v_world, w_body = R_imu_robot^T * w_imu (g_odom_robo.R_ is the robot frame in the IMU frame).
void robotTwist(const DynamicState& imu_state, const BASIC::M3& robo_R, Eigen::Vector3d& v_body,
                Eigen::Vector3d& w_body);

}  // namespace LI2Sup

#endif  // SUPER_LIO_DORA_DATA_WRAPPER_H_
