#include "param_loader.h"

#include <cmath>
#include <map>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "basic/alias.h"
#include "basic/logs.h"
#include "lio/params.h"

using namespace BASIC;

namespace LI2Sup {

namespace {
void flatten(const YAML::Node& n, const std::string& prefix, std::map<std::string, YAML::Node>& out) {
  if (n.IsMap()) {
    for (const auto& kv : n) flatten(kv.second, prefix.empty() ? kv.first.as<std::string>()
                                                              : prefix + "." + kv.first.as<std::string>(), out);
  } else {
    out[prefix] = n;
  }
}
}  // namespace

bool LoadParamFromYaml(const std::string& path, DoraParams* extra) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    LOG(ERROR) << "super_lio_dora: cannot read parameter file " << path << ": " << e.what();
    return false;
  }
  YAML::Node params = root;
  for (const char* ns : {"/**", "super_lio"}) {
    if (root[ns] && root[ns]["ros__parameters"]) { params = root[ns]["ros__parameters"]; break; }
  }
  std::map<std::string, YAML::Node> kv;
  flatten(params, "", kv);
  auto get = [&](const std::string& key, auto def) {
    auto it = kv.find(key);
    return it == kv.end() ? def : it->second.as<decltype(def)>();
  };

  // --- LoadParamFromRos, in order ---
  g_save_map = get("lio.map.save_map", false);
  g_time_eva = get("lio.eva.timer", false);
  g_if_filter = get("lio.map.if_filter", false);
  g_save_map_dir = get("lio.map.save_map_dir", std::string(""));
  g_save_map_dir = resolveSaveMapDir(g_root_dir, g_save_map_dir);
  g_map_name = get("lio.map.map_name", std::string("default"));
  g_map_ds_size = get("lio.map.ds_size", 0.5);
  g_pcd_save_interval = get("lio.map.save_interval", 1);
  g_lidar_topic = get("lio.ros.lidar_topic", std::string("/lidar"));
  g_imu_topic = get("lio.ros.imu_topic", std::string("/imu"));
  g_lidar_type = get("lio.sensor.lidar_type", 0);
  double temp_range_dis = get("lio.sensor.blind", 0.0);
  g_blind2 = temp_range_dis * temp_range_dis;
  temp_range_dis = get("lio.sensor.maxrange", 100.0);
  g_maxrange2 = temp_range_dis * temp_range_dis;
  g_filter_rate = get("lio.sensor.filter_rate", 1);
  g_enable_downsample = get("lio.sensor.enable_downsample", false);
  g_voxel_fliter_size = get("lio.sensor.voxel_fliter_size", 0.2);
  g_gravity_norm = get("lio.sensor.gravity_norm", 9.81);
  g_imu_type = get("lio.sensor.imu_type", 0);
  g_imu_na = get("lio.sensor.imu_na", 0.0);
  g_imu_ng = get("lio.sensor.imu_ng", 0.0);
  g_imu_nba = get("lio.sensor.imu_nba", 0.0);
  g_imu_nbg = get("lio.sensor.imu_nbg", 0.0);

  const std::vector<double> extrinsic_lidar_imu = get("lio.extrinsic.lidar_imu", std::vector<double>(12, 0.0));
  V3 __t(extrinsic_lidar_imu[0], extrinsic_lidar_imu[1], extrinsic_lidar_imu[2]);
  std::vector<scalar> r_data(9);
  for (int i = 0; i < 9; ++i) r_data[i] = static_cast<scalar>(extrinsic_lidar_imu[3 + i]);
  M3 __R(r_data.data());
  g_lidar_imu = SE3(__R, __t);

  const std::vector<double> extrinsic_odom_robo = get("lio.extrinsic.odom_robo", std::vector<double>(6, 0.0));
  __t = V3(extrinsic_odom_robo[0], extrinsic_odom_robo[1], extrinsic_odom_robo[2]);
  auto temp_R = Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(extrinsic_odom_robo[4] * M_PI / 180.0, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(extrinsic_odom_robo[3] * M_PI / 180.0, Eigen::Vector3d::UnitX());
  g_odom_robo.R_ = temp_R.cast<scalar>();
  g_odom_robo.R_ = g_odom_robo.R_.transpose().eval();
  g_odom_robo = SE3(g_odom_robo.R_, __t);
  auto temp_R_yaw =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  g_lidar_robo_yaw = temp_R_yaw.cast<scalar>();

  g_ivox_capacity = get("lio.hash_map.hash_capacity", 1000000);
  g_ivox_resolution = get("lio.hash_map.vox_resolution", 0.5);
  g_kf_type = get("lio.kf.kf_type", 0);
  g_kf_max_iterations = get("lio.kf.kf_max_iterations", 0);
  g_kf_align_gravity = get("lio.kf.kf_align_gravity", false);
  g_kf_quit_eps = get("lio.kf.kf_quit_eps", 0.0);
  g_submap_resolution = get("lio.submap.submap_resolution", 0.0);
  g_submap_capacity = get("lio.submap.submap_capacity", 0);
  g_2_robot = get("lio.output.robot", false);
  g_planner_enable = get("lio.output.planner", false);
  g_2_plan_env_world = get("lio.output.plan_env_world", false);
  g_2_plan_env_body = get("lio.output.plan_env_body", false);
  g_2_ml_map = get("lio.output.ml_map", false);
  g_visual_map = get("lio.output.map", false);
  g_visual_dense = get("lio.output.dense", false);
  g_pub_step = get("lio.output.pub_step", 0);
  g_update_map = get("lio.relocation.update_map", false);
  const std::vector<double> init_pose = get("lio.relocation.init_pose", std::vector<double>(6, 0.0));
  g_init_px = init_pose[0]; g_init_py = init_pose[1]; g_init_pz = init_pose[2];
  g_init_roll = init_pose[3]; g_init_pitch = init_pose[4]; g_init_yaw = init_pose[5];

  // --- DORA_NAV: the declared point format (checked even without `extra`: a bad value is a config error) ---
  const std::string point_format = get("lio.dora.point_format", std::string("MID360"));
  bool known = false;
  for (const char* f : kPointFormats) known = known || point_format == f;
  if (!known) {
    LOG(ERROR) << "super_lio_dora: " << path << ": lio.dora.point_format must be MID360 or XYZITRR, got \""
               << point_format << "\"";
    return false;
  }

  // --- ROSWrapper constructor / setupParams values the node needs ---
  if (extra) {
    extra->point_format = point_format;
    extra->global_frame = get("lio.ros.global_frame", std::string("world"));
    extra->robot_frame = get("lio.ros.robot_frame", std::string("base_link"));
  }
  return true;
}

}  // namespace LI2Sup
