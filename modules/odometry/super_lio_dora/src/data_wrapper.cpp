#include "data_wrapper.h"

namespace LI2Sup {
using namespace dora_nav::source;
void DataWrapper::configureSource(SourceConfig config,SourcePolicy policy) {
  source_policy_=policy;source_state_=std::make_unique<MeasurementBasisState>(std::move(config),std::move(policy));
}
bool DataWrapper::admitSource(std::optional<Basis>& b,const std::string& payload) {
  if(!source_state_)return true;
  if(!b){source_state_->invalidatePrediction();return true;}
  auto binding=source_policy_.bindings.find(b->source_id);
  if(binding==source_policy_.bindings.end()||binding->second!=b->source_instance) {
    b->valid=false;b->reason="unbound_source";source_state_->invalidatePrediction();return true;
  }
  auto it=source_trackers_.try_emplace(b->source_id,b->source_id,binding->second).first;
  auto decision=it->second.observe(*b,payload);
  if(decision==ObservationDecision::duplicate)return false;
  if(decision!=ObservationDecision::accepted){b->valid=false;b->reason="source_order";source_state_->invalidatePrediction();}
  return true;
}
void DataWrapper::invalidateSource() {
  if(source_state_)source_state_->invalidatePrediction();
  if(group_basis_){group_basis_->valid=false;group_basis_->reason="invalid_input";}
  if(published_basis_){published_basis_->valid=false;published_basis_->reason="invalid_input";}
}
std::optional<Basis> DataWrapper::rejectSource() {
  invalidateSource();
  if(!source_state_)return {};
  return source_state_->selectForGroup({});
}
void DataWrapper::push_lidar(const LidarData& data,std::optional<Basis> basis) {
  std::string payload=std::to_string(data.start_time)+":"+std::to_string(data.end_time);
  if(source_state_&&data.pc&&!data.pc->empty())payload.append(reinterpret_cast<const char*>(data.pc->points.data()),data.pc->size()*sizeof(data.pc->points[0]));
  if(admitSource(basis,payload))lidar_buffer_.push_back({data,std::move(basis)});
}


void DataWrapper::push_imu(const IMUData& data,std::optional<Basis> basis) {
  const std::string payload=Json{{"t",data.secs},{"a",{data.acc[0],data.acc[1],data.acc[2]}},{"g",{data.gyr[0],data.gyr[1],data.gyr[2]}}}.dump();
  if(!admitSource(basis,payload))return;
  if (data.secs < last_timestamp_imu_) {   // ROSWrapper: "imu loop back, clear buffer"
    LOG(WARNING) << "imu loop back (" << std::fixed << last_timestamp_imu_ << " -> " << data.secs
                 << "), clear buffers and reset";
    clear();
    reset_ = true;
    imu_buffer_.push_back({data,basis});
    last_timestamp_imu_ = data.secs;
    return;
  }
  imu_buffer_.push_back({data,basis});
  last_timestamp_imu_ = data.secs;
  DynamicState imu_state, robo_state;
  if (eskf_ && eskf_->Predict(data, imu_state, robo_state)) {
    Eigen::Vector3d v_body, w_body;
    robotTwist(imu_state, robo_state.R, v_body, w_body);
    if(source_state_) {
      ConsumedMeasurementIds used;used.imu={basis};
      if(forward_boundary_)used.previous_boundary=forward_boundary_->basis;
      auto observation=source_state_->recordPrediction(used);
      if(on_imu_odom_source)on_imu_odom_source(data.secs,robo_state,v_body,w_body,observation);
    }
    forward_boundary_=ObservedImu{data,basis};
    if(on_imu_odom)on_imu_odom(data.secs, robo_state, v_body, w_body);
  } else if(source_state_) {
    // A false result can mean initialization or rejected dt. The private forward
    // state is not observable; never assert a boundary until a successful Predict.
    forward_boundary_.reset();source_state_->invalidatePrediction();
  }
}

void DataWrapper::clear() {
  lidar_buffer_.clear();
  imu_buffer_.clear();
  lidar_pushed_ = false;
  last_timestamp_imu_ = -1.0;
  last_timestamp_lidar_ = -1.0;
  consumed_={};previous_consumed_.clear();filter_boundary_.reset();forward_boundary_.reset();
  group_basis_.reset();published_basis_.reset();filter_boundary_known_=false;have_robot_=false;
  if(source_state_)source_state_->reset();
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
    meas.lidar = lidar_buffer_.front().data;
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
  consumed_={};consumed_.lidar=lidar_buffer_.front().basis;
  if(eskf_) {
    const auto boundary_time=eskf_->GetTime();
    if(!filter_boundary_||filter_boundary_->data.secs!=boundary_time) {
      filter_boundary_.reset();
      for(const auto& sample:previous_consumed_)if(sample.data.secs==boundary_time)filter_boundary_=sample;
    }
  } else filter_boundary_.reset();
  filter_boundary_known_=published_basis_.has_value()&&filter_boundary_&&filter_boundary_->basis&&filter_boundary_->basis->valid;
  if(filter_boundary_)consumed_.previous_boundary=filter_boundary_->basis;
  previous_consumed_.clear();
  double imu_time = imu_buffer_.front().data.secs;
  meas.imu.clear();
  while ((!imu_buffer_.empty()) && (imu_time < meas.lidar.end_time)) {
    imu_time = imu_buffer_.front().data.secs;
    if (imu_time > meas.lidar.end_time) break;
    meas.imu.push_back(imu_buffer_.front().data);
    consumed_.imu.push_back(imu_buffer_.front().basis);
    previous_consumed_.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }
  if(source_state_)group_basis_=source_state_->selectForGroup(consumed_);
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
  if(source_state_&&group_basis_) {
    published_basis_=*group_basis_;
    if(!filter_boundary_known_){published_basis_->valid=false;published_basis_->reason="unproven_filter_boundary";}
    if(!std::isfinite(state.timestamp)||!robo_position.allFinite()||!robo_R.allFinite()||!state.v.allFinite()) {
      published_basis_->valid=false;published_basis_->reason="nonfinite_filter_state";
    }
    source_state_->acceptUpdate(*published_basis_);
  }
  const BASIC::V3 v_robot = robo_R.transpose() * state.v;
  const Eigen::Quaterniond q(robo_R.cast<double>());
  if(on_odom)on_odom(state.timestamp, robo_position.cast<double>(), q.normalized(), v_robot.cast<double>());
  if(on_odom_source&&published_basis_)on_odom_source(state.timestamp,robo_position.cast<double>(),q.normalized(),v_robot.cast<double>(),*published_basis_);
}

void DataWrapper::pub_cloud_world(const BASIC::CloudPtr& pc, double time) {
  if (on_cloud_world) on_cloud_world(pc, time);
  // the core calls pub_odom(state) and then pub_cloud_world(.., state.timestamp) with the same state
  if ((on_cloud_body||on_cloud_body_source) && have_robot_) {
    BASIC::CloudPtr body(new BASIC::PointCloudType());
    body->reserve(pc->size());
    const BASIC::M3 Rt = robot_R_.transpose();
    for (const auto& pt : pc->points) {
      const BASIC::V3 b = Rt * (BASIC::V3(pt.x, pt.y, pt.z) - robot_t_);
      BASIC::PointType q = pt; q.x = b.x(); q.y = b.y(); q.z = b.z();
      body->push_back(q);
    }
    if(on_cloud_body)on_cloud_body(body, time);
    if(on_cloud_body_source&&published_basis_)on_cloud_body_source(body,time,*published_basis_);
  }
}

}  // namespace LI2Sup
