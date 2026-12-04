#include <dora_nav/source_dora.hpp>
// super_lio_dora_node: Super-LIO (vendored core, GPLv3) as a dora node.
//   inputs : pointcloud  DORA_NAV point cloud in the declared format lio.dora.point_format (absent = MID360):
//                        MID360 (livox_driver POINT_CLOUD_FORMAT=MID360) or XYZITRR (rslidar_sdk); only that one
//                        is parsed, a frame in another format is counted and skipped
//            imu         DORA_NAV IMU JSON (acceleration in g, as the Mid-360 reports it)
//   outputs: odom        base frame (lio.ros.robot_frame) in lio.ros.global_frame at lidar rate, Odometry JSON
//                        (twist.linear = body-frame velocity, as Super-LIO's ROS robot odometry)
//            odom_imu    same at IMU rate (ESKF prediction; twist.linear / twist.angular in the base frame from the
//                        IMU state, ESKF::Predict leaves them empty in the robot state)
//   exit 3  : the IMU clock jumped back (bag loop, driver restart); dora restarts the node (restart_policy: on-failure)
//            cloud_world undistorted scan in the world frame, XYZI binary, every lio.output.pub_step-th frame
//            cloud_body  the same scan in the robot frame with the odom stamp (map localization input);
//                        sent only when the environment variable CLOUD_BODY is 1 or true
//   argv[1]: ROS-format parameter yaml (default: <module>/config/super_lio_default.yaml, robot-neutral: identity
//            extrinsics; the robot's file is rendered by tools/profile, apps/<robot>/gen/super_lio.yaml)
#include <glog/logging.h>

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <dora_nav/dora_c_api.hpp>

#include "data_wrapper.h"
#include "lio/params.h"
#include "lio/super_lio.h"
#include "param_loader.h"
#include "wire_format.h"
#include <dora_nav/source_context.hpp>
#include <dora_nav/source_packet.hpp>

namespace {
constexpr int kExitClockJump = 3;
void send(void* ctx, const char* id, const char* data, size_t len) {
  if (dora_send_output(ctx, id, std::strlen(id), data, len) != 0) std::cerr << "[super_lio_dora] failed to send " << id << "\n";
}
}  // namespace

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  const std::string config = argc > 1 ? argv[1] : std::string(ROOT) + "config/super_lio_default.yaml";
  LI2Sup::DoraParams frames;
  if (!LI2Sup::LoadParamFromYaml(config, &frames)) {
    std::cerr << "[super_lio_dora] cannot load parameters from " << config << "\n";
    return 1;
  }
  std::cout << "[super_lio_dora] parameters: " << config << " | frames " << frames.global_frame << " -> "
            << frames.robot_frame << " | filter_rate " << LI2Sup::g_filter_rate << " | point_format "
            << frames.point_format << std::endl;
  const bool xyzitrr = frames.point_format == "XYZITRR";   // else MID360 (LoadParamFromYaml accepts only these)

  void* ctx = init_dora_context_from_env();
  if (ctx == nullptr) { std::cerr << "[super_lio_dora] failed to init dora context\n"; return 1; }

  auto source_bootstrap=dora_nav::source::bootstrap_dora_from_env(ctx);
  const auto source=source_bootstrap?std::optional(source_bootstrap->take_context()):dora_nav::source::source_context_from_env();
  auto wrapper = std::make_shared<LI2Sup::DataWrapper>();
  uint32_t seq_odom = 0, seq_imu = 0;
  wrapper->on_odom = [&](double t, const Eigen::Vector3d& p, const Eigen::Quaterniond& q, const Eigen::Vector3d& v) {
    const auto s = super_lio_dora::odomToJson(t, seq_odom++, p, q, v, Eigen::Vector3d::Zero(),
                                              frames.global_frame.c_str(), frames.robot_frame.c_str());
    send(ctx, "odom", s.data(), s.size());
  };
  wrapper->on_imu_odom = [&](double t, const LI2Sup::DynamicState& st, const Eigen::Vector3d& v_body,
                             const Eigen::Vector3d& w_body) {
    const Eigen::Matrix3d R = st.R.cast<double>();
    const auto s = super_lio_dora::odomToJson(t, seq_imu++, st.p.cast<double>(), Eigen::Quaterniond(R).normalized(),
                                              v_body, w_body, frames.global_frame.c_str(),
                                              frames.robot_frame.c_str());
    send(ctx, "odom_imu", s.data(), s.size());
  };
  wrapper->on_cloud_world = [&](const BASIC::CloudPtr& pc, double t) {
    const auto b = super_lio_dora::cloudToXyzi(t, pc);
    send(ctx, "cloud_world", b.data(), b.size());
  };
  const char* cb = std::getenv("CLOUD_BODY");
  const bool cloud_body = cb != nullptr && (std::string(cb) == "1" || std::string(cb) == "true");
  std::cout << "[super_lio_dora] cloud_body output " << (cloud_body ? "on" : "off (CLOUD_BODY unset)") << std::endl;
  if (cloud_body) {
    wrapper->on_cloud_body = [&](const BASIC::CloudPtr& pc, double t) {
      const auto b = super_lio_dora::cloudToXyzi(t, pc);
      send(ctx, "cloud_body", b.data(), b.size());
    };
  }

  if(source) {
    source->input_frames.at("imu");source->input_frames.at("pointcloud_execution");
    wrapper->configureSource(source->output,source->policy);
    wrapper->on_odom=nullptr;wrapper->on_imu_odom=nullptr;
    wrapper->on_odom_source=[&](double t,const Eigen::Vector3d& p,const Eigen::Quaterniond& q,const Eigen::Vector3d& v,const dora_nav::source::Basis& b) {
      auto value=super_lio_dora::odomWithBasis(t,seq_odom++,p,q,v,Eigen::Vector3d::Zero(),frames.global_frame.c_str(),frames.robot_frame.c_str(),b).dump();
      send(ctx,"odom",value.data(),value.size());
    };
    wrapper->on_imu_odom_source=[&](double t,const LI2Sup::DynamicState& st,const Eigen::Vector3d& v,const Eigen::Vector3d& w,const dora_nav::source::Basis& b) {
      auto value=super_lio_dora::odomWithBasis(t,seq_imu++,st.p.cast<double>(),Eigen::Quaterniond(st.R.cast<double>()).normalized(),v,w,frames.global_frame.c_str(),frames.robot_frame.c_str(),b).dump();
      send(ctx,"odom_imu",value.data(),value.size());
    };
    if(cloud_body)wrapper->on_cloud_body_source=[&](const BASIC::CloudPtr& pc,double t,const dora_nav::source::Basis& b) {
      const auto raw=super_lio_dora::cloudToXyzi(t,pc);
      auto packet=dora_nav::source::wrap_cloud("XYZI",frames.robot_frame,b,std::string_view(raw.data(),raw.size()));
      send(ctx,"cloud_body_execution",packet.data(),packet.size());
    };
  }
  wrapper->on_source_invalid=[&](const dora_nav::source::Basis& basis) {
    dora_nav::source::Json value={{"frame",frames.global_frame}};dora_nav::source::attach_basis(value,basis);
    auto text=value.dump();send(ctx,"odom",text.data(),text.size());send(ctx,"odom_imu",text.data(),text.size());
  };
  auto lio = std::make_shared<LI2Sup::SuperLIO>();
  lio->setDataWrapper(wrapper);
  lio->init();

  size_t bad_clouds = 0, empty_clouds = 0, bad_imu = 0;
  std::vector<super_lio_dora::Mid360Point> pts;
  std::vector<super_lio_dora::XyzitrrPoint> xpts;
  while (true) {
    void* event = dora_nav::source::next_source_event(ctx,source_bootstrap.get());
    if (event == nullptr) break;
    const auto type = read_dora_event_type(event);
    if (type == DoraEventType_Stop) { free_dora_event(event); std::cout << "[super_lio_dora] stop" << std::endl; break; }
    if (type == DoraEventType_Input) {
      char* id_ptr; size_t id_len; char* data; size_t len;
      read_dora_input_id(event, &id_ptr, &id_len);
      read_dora_input_data(event, &data, &len);
      const std::string id(id_ptr, id_len);
      const std::string wire(data,len);
      auto reject_source=[&]{wrapper->rejectSource(id,wire);};
      try {
      if ((!source&&id == "pointcloud")||(source&&id=="pointcloud_execution")) {
        std::optional<dora_nav::source::Basis> basis;
        std::optional<dora_nav::source::OwnedCloudPacket> packet;
        if(source) {
          packet=dora_nav::source::parse_cloud_source(std::string_view(data,len),frames.point_format,source->input_frames.at("pointcloud_execution"));
          basis=packet->basis;data=packet->raw.data();len=packet->raw.size();
        }
        double stamp = 0; LI2Sup::LidarData lidar;
        if (xyzitrr) {                                     // RoboSense (rslidar_sdk POINT_CLOUD_FORMAT=XYZITRR)
          if (!super_lio_dora::parseXyzitrr(data, len, stamp, xpts)) {
            if(source)reject_source();
            if (bad_clouds++ % 100 == 0) std::cerr << "[super_lio_dora] not an XYZITRR point cloud (" << len << " bytes; lio.dora.point_format XYZITRR), skipped\n";
          } else if (super_lio_dora::xyzitrrToLidarData(stamp, xpts, LI2Sup::g_filter_rate, LI2Sup::g_blind2,
                                                        LI2Sup::g_maxrange2, lidar)) {
            wrapper->push_lidar(lidar,basis);
          } else {
            if(source)reject_source();
            if (empty_clouds++ % 100 == 0)
            std::cerr << "[super_lio_dora] XYZITRR frame with no usable point (" << xpts.size() << " points), skipped\n";
          }
        } else if (!super_lio_dora::parseMid360(data, len, stamp, pts)) {
          if(source)reject_source();
            if (bad_clouds++ % 100 == 0) std::cerr << "[super_lio_dora] not a MID360 point cloud (" << len << " bytes; lio.dora.point_format MID360), skipped\n";
        } else if (super_lio_dora::toLidarData(stamp, pts, LI2Sup::g_filter_rate, LI2Sup::g_blind2,
                                               LI2Sup::g_maxrange2, lidar)) {
          wrapper->push_lidar(lidar,basis);
        } else if(source)reject_source();
      } else if (id == "imu") {
        LI2Sup::IMUData imu;
        if (super_lio_dora::parseImuJson(data, len, imu)) {
          std::optional<dora_nav::source::Basis> basis;
          if(source) {
            auto value=dora_nav::source::parse_json_strict(std::string_view(data,len));
            basis=dora_nav::source::parse_imu_source(value,source->input_frames.at("imu"));
            if(!imu.acc.allFinite()||!imu.gyr.allFinite()||!std::isfinite(imu.secs))throw std::invalid_argument("nonfinite IMU");
          }
          wrapper->push_imu(imu,basis);
        }
        else {if(source)reject_source();if (bad_imu++ % 100 == 0) std::cerr << "[super_lio_dora] bad IMU JSON (" << len << " bytes), skipped\n";}
      }
      } catch(const std::exception& e) {if(source)reject_source();std::cerr<<"[super_lio_dora] source rejected: "<<e.what()<<"\n";}
      if (wrapper->consume_reset()) {
        // The core keeps per-run state in function statics (kf_init's IMU mean, ...) and the vendored core stays
        // untouched, so a clean restart is a new process: exit non-zero and let dora restart the node
        // (restart_policy: on-failure in apps/super_lio.yml).
        std::cerr << "[super_lio_dora] IMU clock jumped back: saving the map and exiting so dora restarts the node\n";
        free_dora_event(event);
        lio->saveMap();
        free_dora_context(ctx);
        return kExitClockJump;
      }
      lio->process();
    }
    free_dora_event(event);
  }
  lio->saveMap();
  lio->printTimeRecord();
  free_dora_context(ctx);
  return 0;
}
