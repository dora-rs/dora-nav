#include "data_wrapper.h"

namespace LI2Sup {

void DataWrapper::push_imu(const IMUData& data) {
  if (data.secs < last_timestamp_imu_) {   // ROSWrapper: "imu loop back, clear buffer"
    LOG(WARNING) << "imu loop back (" << std::fixed << last_timestamp_imu_ << " -> " << data.secs
                 << "), clear buffers and reset";
    clear();
    reset_ = true;
    imu_buffer_.push_back(data);
    last_timestamp_imu_ = data.secs;
    return;
  }
  imu_buffer_.push_back(data);
  last_timestamp_imu_ = data.secs;
  DynamicState imu_state, robo_state;
  if (eskf_ && eskf_->Predict(data, imu_state, robo_state) && on_imu_odom) {
    Eigen::Vector3d v_body, w_body;
    robotTwist(imu_state, robo_state.R, v_body, w_body);
    on_imu_odom(data.secs, robo_state, v_body, w_body);
  }
}

void DataWrapper::clear() {
  lidar_buffer_.clear();
  imu_buffer_.clear();
  lidar_pushed_ = false;
  last_timestamp_imu_ = -1.0;
  last_timestamp_lidar_ = -1.0;
}

void robotTwist(const DynamicState& imu_state, const BASIC::M3& robo_R, Eigen::Vector3d& v_body,
                Eigen::Vector3d& w_body) {
  v_body = (robo_R.transpose() * imu_state.v).cast<double>();
  w_body = (g_odom_robo.R_.transpose() * imu_state.w).cast<double>();
}

bool DataWrapper::sync_measure(MeasureGroup& meas) {
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }
  if (!lidar_pushed_) {
    meas.lidar = lidar_buffer_.front();
    lidar_pushed_ = true;
  }
  if (last_timestamp_lidar_ > meas.lidar.end_time) {
    LOG_EVERY_N(WARNING, 50) << "lidar frame ending " << std::fixed << meas.lidar.end_time
                             << " is older than the last one (" << last_timestamp_lidar_ << "), dropped";
    lidar_buffer_.pop_front();
    lidar_pushed_ = false;
    return false;
  }
  if (last_timestamp_imu_ < meas.lidar.end_time) {
    return false;
  }
  double imu_time = imu_buffer_.front().secs;
  meas.imu.clear();
  while ((!imu_buffer_.empty()) && (imu_time < meas.lidar.end_time)) {
    imu_time = imu_buffer_.front().secs;
    if (imu_time > meas.lidar.end_time) break;
    meas.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }
  last_timestamp_lidar_ = meas.lidar.end_time;
  lidar_buffer_.pop_front();
  lidar_pushed_ = false;
  return true;
}

void DataWrapper::pub_odom(const NavState& state) {
  // ROSWrapper::pub_odom (pub_odom_robot_): robot = IMU pose composed with g_odom_robo
  const BASIC::V3 robo_position = state.R.R_ * (-g_odom_robo.R_ * g_odom_robo.t_) + state.p;
  const BASIC::M3 robo_R = state.R.R_ * g_odom_robo.R_;
  robot_R_ = robo_R; robot_t_ = robo_position; have_robot_ = true;
  if (!on_odom) return;
  const BASIC::V3 v_robot = robo_R.transpose() * state.v;
  const Eigen::Quaterniond q(robo_R.cast<double>());
  on_odom(state.timestamp, robo_position.cast<double>(), q.normalized(), v_robot.cast<double>());
}

void DataWrapper::pub_cloud_world(const BASIC::CloudPtr& pc, double time) {
  if (on_cloud_world) on_cloud_world(pc, time);
  // the core calls pub_odom(state) and then pub_cloud_world(.., state.timestamp) with the same state
  if (on_cloud_body && have_robot_) {
    BASIC::CloudPtr body(new BASIC::PointCloudType());
    body->reserve(pc->size());
    const BASIC::M3 Rt = robot_R_.transpose();
    for (const auto& pt : pc->points) {
      const BASIC::V3 b = Rt * (BASIC::V3(pt.x, pt.y, pt.z) - robot_t_);
      BASIC::PointType q = pt; q.x = b.x(); q.y = b.y(); q.z = b.z();
      body->push_back(q);
    }
    on_cloud_body(body, time);
  }
}

}  // namespace LI2Sup
