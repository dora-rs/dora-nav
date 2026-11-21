#include "driver_config.h"

#include <yaml-cpp/yaml.h>

namespace loc_refine_dora {
namespace {
template <typename T>
void get(const YAML::Node& n, const char* key, T& v) {
  if (n[key]) v = n[key].as<T>();
}
}  // namespace

bool loadDriverConfig(const std::string& yaml_path, DriverConfig& c) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const std::exception&) {
    return false;
  }
  YAML::Node p = root;   // ROS format: <node>: ros__parameters: {...}
  if (root.IsMap() && root["ros__parameters"]) p = root["ros__parameters"];
  else if (root.IsMap() && root.size() == 1 && root.begin()->second.IsMap() && root.begin()->second["ros__parameters"])
    p = root.begin()->second["ros__parameters"];
  if (!p.IsMap()) return false;
  try {
    get(p, "map_pcd", c.map_pcd); get(p, "window_s", c.window_s); get(p, "min_points", c.min_points);
    get(p, "min_range", c.min_range); get(p, "trust_stale_s", c.trust_stale_s);
    get(p, "max_scan_age_s", c.max_scan_age_s); get(p, "max_carry_m", c.max_carry_m);
    auto& r = c.reloc;
    get(p, "solver_min_points", r.min_points); get(p, "km_voxel", r.km_voxel); get(p, "min_inliers", r.min_inliers);
    get(p, "gicp_downsample", r.gicp_downsample); get(p, "gicp_max_corr", r.gicp_max_corr);
    get(p, "inlier_dist", r.inlier_dist); get(p, "min_overlap", r.min_overlap); get(p, "max_z", r.max_z);
    get(p, "max_roll_pitch_deg", r.max_roll_pitch_deg); get(p, "ambiguity_margin", r.ambiguity_margin);
    get(p, "distinct_m", r.distinct_m); get(p, "distinct_deg", r.distinct_deg); get(p, "alt_candidates", r.alt_candidates);
    get(p, "grid_res", r.grid_res); get(p, "field_sigma", r.field_sigma); get(p, "search_step", r.search_step);
    get(p, "yaw_step_deg", r.yaw_step_deg); get(p, "band_zmin", r.band_zmin); get(p, "band_zmax", r.band_zmax);
    get(p, "scan_2d_voxel", r.scan_2d_voxel); get(p, "peak_sep_m", r.peak_sep_m); get(p, "peak_sep_deg", r.peak_sep_deg);
    get(p, "min_band_points", r.min_band_points);
    auto& f = c.fsm;
    get(p, "lost_trigger_s", f.lost_trigger_s); get(p, "converge_timeout_s", f.converge_timeout_s);
    get(p, "min_converging_s", f.min_converging_s); get(p, "max_attempts", f.max_attempts);
    get(p, "failed_retry_s", f.failed_retry_s); get(p, "agree_m", f.agree_m); get(p, "agree_deg", f.agree_deg);
  } catch (const std::exception&) {
    return false;   // a key with the wrong type
  }
  return true;
}

}  // namespace loc_refine_dora
