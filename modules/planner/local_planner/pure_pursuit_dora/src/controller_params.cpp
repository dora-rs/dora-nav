#include "controller_params.h"

#include <fstream>

#include <nlohmann/json.hpp>

namespace pure_pursuit {

bool loadControllerParams(const std::string& path, ControllerParams& p, std::string& err) {
  std::ifstream f(path);
  if (!f) { err = "cannot open " + path; return false; }
  try {
    nlohmann::json j; f >> j;
#define GET(k) p.k = j.value(#k, p.k)
    GET(plan_input); GET(require_loc_status);
    GET(desired_linear_vel); GET(lookahead_dist); GET(min_lookahead_dist); GET(max_lookahead_dist); GET(lookahead_time);
    GET(use_velocity_scaled_lookahead_dist); GET(use_rotate_to_heading); GET(rotate_to_heading_min_angle);
    GET(rotate_to_heading_angular_vel); GET(use_regulated_linear_velocity_scaling); GET(regulated_linear_scaling_min_radius);
    GET(regulated_linear_scaling_min_speed); GET(approach_velocity_scaling_dist); GET(min_approach_linear_velocity);
    GET(max_angular_vel); GET(min_linear_vel); GET(final_heading_min_angular_vel); GET(final_heading_gain); GET(use_collision_detection); GET(max_allowed_time_to_collision); GET(xy_goal_tolerance);
    GET(yaw_goal_tolerance); GET(progress_required_movement_radius); GET(progress_movement_time_allowance);
    GET(stop_zone_max_points); GET(path_timeout_s); GET(scan_timeout_s); GET(pose_timeout_s);
    GET(allow_reversing); GET(max_reverse_vel); GET(max_curvature); GET(cusp_dwell_s); GET(cusp_tolerance);
    GET(final_heading_in_place); GET(cusp_latch); GET(cusp_standstill_vel); GET(standstill_timeout_s);
    GET(progress_heading_rad); GET(replan_at_cusp); GET(replan_timeout_s); GET(replan_min_move_m);
    GET(final_heading_replans); GET(publish_phase); GET(carrot_extend);
    GET(feedback_tracking); GET(feedback_k_heading); GET(feedback_k_lateral); GET(feedback_preview_s);
#undef GET
    for (const char* k : {"footprint", "stop_zone", "self_filter"}) {
      auto& dst = std::string(k) == "footprint" ? p.footprint : std::string(k) == "stop_zone" ? p.stop_zone : p.self_filter;
      if (!j.contains(k)) continue;
      dst.clear();
      for (const auto& v : j[k]) dst.push_back({v.at(0).get<double>(), v.at(1).get<double>()});
    }
  } catch (const std::exception& e) { err = path + ": " + e.what(); return false; }
  if (p.plan_input != "legacy" && p.plan_input != "astar_v2" && p.plan_input != "timed_v2") {
    err = path + ": unknown plan_input";
    return false;
  }
  if (p.plan_input == "legacy" ? p.require_loc_status
                               : (p.allow_reversing || !(p.pose_timeout_s > 0 && p.path_timeout_s > 0))) {
    err = path + ": loc_status requires v2 and v2 requires forward mode and positive pose/path timeouts";
    return false;
  }
  if (!(p.cusp_standstill_vel >= 0 && p.standstill_timeout_s >= 0 && p.progress_heading_rad >= 0 &&
        p.replan_timeout_s > 0 && p.replan_min_move_m >= 0 && p.final_heading_replans >= 0)) {
    err = path + ": cusp_standstill_vel, standstill_timeout_s, progress_heading_rad, replan_min_move_m and "
                 "final_heading_replans must be >= 0, replan_timeout_s > 0";
    return false;
  }
  if (!(p.feedback_k_heading >= 0 && p.feedback_k_lateral >= 0 && p.feedback_preview_s >= 0)) {
    err = path + ": feedback_k_heading, feedback_k_lateral and feedback_preview_s must be >= 0";
    return false;
  }
  if (p.feedback_tracking && !p.allow_reversing) {
    err = path + ": feedback_tracking needs allow_reversing (the Ackermann segment mode)";
    return false;
  }
  if (!p.self_filter.empty() && p.self_filter.size() < 3) { err = path + ": self_filter needs >= 3 vertices"; return false; }
  if (p.use_collision_detection && p.footprint.size() < 3) { err = path + ": use_collision_detection needs a footprint"; return false; }
  return true;
}

}  // namespace pure_pursuit
