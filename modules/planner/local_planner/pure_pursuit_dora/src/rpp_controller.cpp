#include "rpp_controller.h"

#include <algorithm>
#include <cmath>

namespace pure_pursuit {

namespace {
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
double sgn(double x) { return x < 0 ? -1.0 : 1.0; }
}  // namespace

RppController::RppController(ControllerParams p) : p_(std::move(p)) {
  if (p_.footprint.size() >= 3) footprint_.emplace(p_.footprint);
  if (p_.stop_zone.size() >= 3) stop_zone_.emplace(p_.stop_zone);
}

void RppController::end(const std::string& state, const std::string& reason) {
  state_ = state;
  events_.push_back({id_, state, reason});
  path_.clear();
}

void RppController::setGoal(double, const std::string& id, double x, double y, std::optional<double> yaw) {
  if (state_ == "ACTIVE" && id != id_) end("CANCELED", "preempted");
  id_ = id; gx_ = x; gy_ = y; gyaw_ = yaw;
  state_ = "ACTIVE";
  events_.push_back({id_, "ACTIVE", ""});
  path_.clear(); nearest_ = 0; xy_latched_ = false; anchor_.reset();
  if (pending_path_ && pending_path_->id == id) {  // its path came first
    const PendingPath p = *pending_path_;
    pending_path_.reset();
    setPath(p.t, p.id, p.poses, p.error, p.reason);
  }
}

void RppController::setPath(double t, const std::string& goal_id, const std::vector<std::array<double, 2>>& poses,
                            bool error, const std::string& reason) {
  if (goal_id != id_) {  // not the current goal: keep it in case its goal is still on the way
    pending_path_ = PendingPath{goal_id, poses, error, reason, t};
    return;
  }
  if (state_ != "ACTIVE") return;
  if (error) { end("ABORTED", reason.empty() ? "no_path" : reason); return; }
  path_ = poses; path_t_ = t; nearest_ = 0;
}

void RppController::cancel(double, const std::string& reason) {
  if (state_ == "ACTIVE") end("CANCELED", reason);
}

void RppController::onScan(double t, const nav_costmap::LaserScan& scan) {
  scan_t_ = t;
  scan_pts_ = nav_costmap::scanToPoints(scan);
  in_zone_ = stop_zone_ ? nav_costmap::countInPolygon(scan, *stop_zone_) : 0;
}

bool RppController::collisionAhead(double v, double w) const {
  if (!p_.use_collision_detection || !footprint_ || scan_pts_.empty()) return false;
  const double dt = 0.05;
  double x = 0, y = 0, th = 0;
  for (double s = dt; s <= p_.max_allowed_time_to_collision + 1e-9; s += dt) {
    x += v * dt * std::cos(th); y += v * dt * std::sin(th); th += w * dt;
    const nav_costmap::Pose2D at{x, y, th};
    for (const auto& q : scan_pts_)
      if (footprint_->contains(at, q[0], q[1])) return true;
  }
  return false;
}

RppController::Output RppController::update(double t, const nav_costmap::Pose2D& pose, double v_meas, std::optional<double> pose_t) {
  Output o;
  auto finish = [&](const char* why) { o.v = 0; o.w = 0; o.why = why; o.events.insert(o.events.end(), events_.begin(), events_.end()); events_.clear(); return o; };
  if (state_ != "ACTIVE") return finish(state_ == "IDLE" ? "idle" : "done");
  if (p_.pose_timeout_s > 0 && pose_t && t - *pose_t > p_.pose_timeout_s) return finish("stale_pose");
  // progress checker (Nav2 SimpleProgressChecker)
  if (!anchor_ || std::hypot(pose.x - anchor_->x, pose.y - anchor_->y) >= p_.progress_required_movement_radius) {
    anchor_ = pose; anchor_t_ = t;
  } else if (t - anchor_t_ > p_.progress_movement_time_allowance) {
    end("ABORTED", "no_progress");
    return finish("no_progress");
  }
  if (p_.scan_timeout_s > 0 && (!scan_t_ || t - *scan_t_ > p_.scan_timeout_s)) return finish("scan_stale");
  auto guarded = [&](double v, double w, const char* why) {
    if (stop_zone_ && in_zone_ > p_.stop_zone_max_points) return finish("collision_stop");  // Nav2: > max_points
    if (collisionAhead(v, w)) return finish("collision_ahead");
    o.v = std::max(0.0, v); o.w = std::clamp(w, -p_.max_angular_vel, p_.max_angular_vel); o.why = why;
    o.events.insert(o.events.end(), events_.begin(), events_.end()); events_.clear();
    return o;
  };
  // stateful goal checker (Nav2 SimpleGoalChecker)
  const double tx = path_.empty() ? gx_ : path_.back()[0], ty = path_.empty() ? gy_ : path_.back()[1];  // Nav2 end_pose_
  if (!xy_latched_ && std::hypot(tx - pose.x, ty - pose.y) <= p_.xy_goal_tolerance) xy_latched_ = true;
  if (xy_latched_) {
    if (!gyaw_) { end("SUCCEEDED", ""); return finish("succeeded"); }
    const double e = wrap(*gyaw_ - pose.yaw);
    if (std::fabs(e) <= p_.yaw_goal_tolerance) { end("SUCCEEDED", ""); return finish("succeeded"); }
    return guarded(0.0, sgn(e) * std::min(p_.rotate_to_heading_angular_vel, std::max(p_.final_heading_min_angular_vel, p_.final_heading_gain * std::fabs(e))), "final_heading");
  }
  if (path_.size() < 2) return finish("no_path");
  if (p_.path_timeout_s > 0 && t - path_t_ > p_.path_timeout_s) return finish("stale_path");
  // nearest path point (monotonic along the path)
  double best = 1e18;
  for (size_t i = nearest_; i < path_.size(); ++i) {
    const double d = std::hypot(path_[i][0] - pose.x, path_[i][1] - pose.y);
    if (d < best) { best = d; nearest_ = i; }
  }
  const double L = p_.use_velocity_scaled_lookahead_dist
                       ? std::clamp(std::fabs(v_meas) * p_.lookahead_time, p_.min_lookahead_dist, p_.max_lookahead_dist)
                       : p_.lookahead_dist;
  size_t ci = path_.size() - 1;
  for (size_t i = nearest_; i < path_.size(); ++i)
    if (std::hypot(path_[i][0] - pose.x, path_[i][1] - pose.y) >= L) { ci = i; break; }
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double dx = path_[ci][0] - pose.x, dy = path_[ci][1] - pose.y;
  const double cx = c * dx + s * dy, cy = -s * dx + c * dy;
  const double alpha = std::atan2(cy, cx);
  if (p_.use_rotate_to_heading && std::fabs(alpha) > p_.rotate_to_heading_min_angle)
    return guarded(0.0, sgn(alpha) * p_.rotate_to_heading_angular_vel, "rotate_to_heading");
  const double d2 = cx * cx + cy * cy;
  const double kappa = d2 > 1e-12 ? 2.0 * cy / d2 : 0.0;
  double v = p_.desired_linear_vel;
  if (p_.use_regulated_linear_velocity_scaling && std::fabs(kappa) > 1e-9) {
    const double r = 1.0 / std::fabs(kappa);
    if (r < p_.regulated_linear_scaling_min_radius) v = std::max(v * r / p_.regulated_linear_scaling_min_radius, p_.regulated_linear_scaling_min_speed);
  }
  double remaining = best;
  for (size_t i = nearest_ + 1; i < path_.size(); ++i) remaining += std::hypot(path_[i][0] - path_[i - 1][0], path_[i][1] - path_[i - 1][1]);
  if (remaining < p_.approach_velocity_scaling_dist)
    v = std::min(v, std::max(v * remaining / p_.approach_velocity_scaling_dist, p_.min_approach_linear_velocity));
  if (v > 0.0 && p_.min_linear_vel > 0.0) v = std::min(p_.desired_linear_vel, std::max(v, p_.min_linear_vel));  // forward-speed floor
  return guarded(v, v * kappa, "follow");
}

}  // namespace pure_pursuit
