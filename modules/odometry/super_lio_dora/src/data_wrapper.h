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
#include "measurement_basis.h"
#include <dora_nav/source_ingress.hpp>

namespace LI2Sup {
struct ObservedImu {IMUData data;std::optional<Basis> basis;};
struct ObservedLidar {LidarData data;std::optional<Basis> basis;};

class DataWrapper {
 public:
  using Ptr = std::shared_ptr<DataWrapper>;

  // --- inputs (from the dora node) ---
  // Mirrors ROSWrapper::imuHandler, except that an IMU sample older than the last one (bag loop, driver restart)
  // clears all buffers and timestamps (ROSWrapper::clear) and raises the reset flag: ROS only cleared the IMU buffer,
  // so every later lidar frame was dropped as older than the last one and odom went silent.
  // Once the ESKF is set, each sample is propagated and the robot state is reported through on_imu_odom.
  void push_imu(const IMUData& d,std::optional<Basis> basis=std::nullopt);
  void push_lidar(const LidarData& d,std::optional<Basis> basis=std::nullopt);
  void configureSource(SourceConfig config,SourcePolicy policy);
  const ConsumedMeasurementIds& consumedMeasurements() const {return consumed_;}
  void invalidateSource();
  std::optional<Basis> rejectSource(const std::string& slot={},std::string_view wire={});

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
  std::function<void(const Basis&)> on_source_invalid;
  std::function<void(double,const Eigen::Vector3d&,const Eigen::Quaterniond&,const Eigen::Vector3d&,const Basis&)> on_odom_source;
  std::function<void(double,const DynamicState&,const Eigen::Vector3d&,const Eigen::Vector3d&,const Basis&)> on_imu_odom_source;
  std::function<void(const BASIC::CloudPtr&,double,const Basis&)> on_cloud_body_source;

  // true once after an IMU loop back: the core's state (ESKF time, map, kf_init statics) belongs to the old clock,
  // so the node restarts Super-LIO
  bool consume_reset() { const bool r = reset_; reset_ = false; return r; }
  void clear();   // ROSWrapper::clear

  size_t imu_buffer_size() const { return imu_buffer_.size(); }
  size_t lidar_buffer_size() const { return lidar_buffer_.size(); }

 private:
  std::deque<ObservedImu> imu_buffer_;
  std::deque<ObservedLidar> lidar_buffer_;
  std::unique_ptr<MeasurementBasisState> source_state_;
  SourcePolicy source_policy_;
  std::unique_ptr<dora_nav::source::SourceInputs> source_inputs_;
  bool admitSource(const std::string&,std::optional<Basis>&,const std::string&);
  ConsumedMeasurementIds consumed_;
  std::vector<ObservedImu> previous_consumed_;
  std::optional<ObservedImu> filter_boundary_,forward_boundary_;
  std::optional<Basis> group_basis_,published_basis_;
  bool filter_boundary_known_=false;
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
