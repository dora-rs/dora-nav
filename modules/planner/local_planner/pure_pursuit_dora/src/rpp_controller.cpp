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
  if (p_.self_filter.size() >= 3) self_filter_.emplace(p_.self_filter);
}

void RppController::end(const std::string& state, const std::string& reason) {
  if (active()) plans_.retire(id_, execution_);
  state_ = state;
  nlohmann::json result;
  if(state=="SUCCEEDED") {
    result={{"goal",{{"frame","map"},{"x",gx_},{"y",gy_},{"yaw",gyaw_?nlohmann::json(*gyaw_):nlohmann::json()}}},
            {"final_pose",{{"frame","map"},{"x",last_pose_.x},{"y",last_pose_.y},{"yaw",last_pose_.yaw}}},
            {"tolerance",{{"position_m",p_.xy_goal_tolerance},{"yaw_rad",p_.yaw_goal_tolerance}}},
            {"basis","dora-nav/rpp-controller"}};
  }
  events_.push_back({id_, state, reason, execution_,result});
  path_.clear();
}

RppController::Output RppController::rejectPose(double t,const std::string& reason) {
  if(active())end("ABORTED",reason);
  Output out;out.execution=execution_;out.why=reason;out.events.swap(events_);
  replan_out_.reset();noteCommand(t,0);return out;
}

bool RppController::setGoal(double, const std::string& id, double x, double y, std::optional<double> yaw, const nlohmann::json& execution) {
  if (!execution_goals_.admit(id,x,y,yaw,execution)) return false;
  if (state_ == "ACTIVE" && id != id_) end("CANCELED", "preempted");
  if (active()) plans_.retire(id_, execution_);
  execution_=execution;
  id_ = id; gx_ = x; gy_ = y; gyaw_ = yaw;
  state_ = "ACTIVE";
  events_.push_back({id_, "ACTIVE", "", execution_});
  path_.clear(); nearest_ = 0; xy_latched_ = false; anchor_.reset();
  dirs_.clear(); segs_.clear(); seg_ = 0;
  cusp_latched_ = false; replan_.reset(); replan_out_.reset(); replan_poses_.clear(); fh_replans_ = 0;
  if (pending_path_ && pending_path_->id == id) {  // its path came first
    const PendingPath p = *pending_path_;
    pending_path_.reset();
    setPath(p.t, p.id, p.poses, p.error, p.reason, p.dirs, -1, p.execution);
  }
  return true;
}

void RppController::setPath(double t, const std::string& goal_id, const std::vector<std::array<double, 2>>& poses,
                            bool error, const std::string& reason, const std::vector<int>& dirs, int replan_seq, const nlohmann::json& execution) {
  if (goal_id != id_) {  // not the current goal: keep it in case its goal is still on the way
    if (replan_seq < 0) pending_path_ = PendingPath{goal_id, poses, error, reason, t, dirs, execution};
    return;
  }
  if (execution!=execution_) return;
  if (state_ != "ACTIVE") return;
  // an answer to a replan request: the one awaited, or a late one (its request was given up) that is ignored
  const bool answer = replan_seq >= 0 && replan_ && replan_->seq == replan_seq;
  if (replan_seq >= 0 && !answer) return;
  if (error) {
    if (answer) { replanFailed(); return; }  // a failed replan never ends the goal by itself
    end("ABORTED", reason.empty() ? "no_path" : reason);
    return;
  }
  if (answer) {  // drive the new path from its start
    replan_.reset();
    path_ = poses; path_t_ = t; nearest_ = 0; cusp_latched_ = false;
    buildSegments(dirs);
    return;
  }
  if (p_.allow_reversing && poses == path_ && dirs == dirs_) { path_t_ = t; return; }  // sent again: keep the place on it
  path_ = poses; path_t_ = t; nearest_ = 0; cusp_latched_ = false;
  if (p_.allow_reversing) buildSegments(dirs);
}

bool RppController::dwelt(double t) const {
  if (!zero_since_) return false;
  if (p_.cusp_standstill_vel <= 0) return t - *zero_since_ >= p_.cusp_dwell_s;
  if (still_since_ && t - std::max(*zero_since_, *still_since_) >= p_.cusp_dwell_s) return true;
  return t - *zero_since_ >= p_.cusp_dwell_s + p_.standstill_timeout_s;  // the twist never read still: dwelt anyway
}

// Not while a request is out, and not at the pose of an earlier one (within replan_min_move_m and 0.1 rad): a new path
// starting with a cusp at the robot, or two plans whose first moves lead to each other's start.
bool RppController::wantReplan(const nav_costmap::Pose2D& pose) const {
  if (replan_) return false;
  for (const auto& q : replan_poses_)
    if (std::hypot(pose.x - q.x, pose.y - q.y) < p_.replan_min_move_m && std::fabs(wrap(pose.yaw - q.yaw)) < 0.1)
      return false;
  return true;
}


void RppController::requestReplan(double t, const char* reason) {
  replan_ = PendingReplan{++replan_seq_, t, reason};
  replan_poses_.push_back(last_pose_);
  replan_out_ = ReplanRequest{id_, replan_seq_, reason};
}

// No usable answer: at a cusp go on along the current path (not asking again from here); at the goal: ABORTED.
void RppController::replanFailed() {
  const bool at_goal = replan_ && replan_->reason == "final_heading";
  replan_.reset();
  if (at_goal) end("ABORTED", "final_heading");
}

void RppController::buildSegments(const std::vector<int>& dirs) {
  dirs_ = dirs; segs_.clear(); seg_ = 0;
  if (path_.empty()) return;
  auto dir = [&](size_t i) { return i < dirs.size() && dirs[i] < 0 ? -1 : 1; };
  size_t begin = 0;  // pose 0 only starts the path (its dir is the first segment's)
  for (size_t i = 2; i < path_.size(); ++i)
    if (dir(i) != dir(i - 1)) { segs_.push_back({begin, i - 1, dir(i - 1)}); begin = i - 1; }
  segs_.push_back({begin, path_.size() - 1, dir(path_.size() > 1 ? path_.size() - 1 : 0)});
  // feedback_tracking: each piece's curvature (dheading / ds along the heading), the mean of its ends' turns within
  // its segment (a segment of one piece: 0, a straight chord)
  kpiece_.assign(path_.size(), 0.0);
  if (!p_.feedback_tracking) return;
  for (const Segment& s : segs_) {
    auto turn = [&](size_t i) {  // at pose i, begin < i < end
      const double ha = hop(i), hb = hop(i + 1);
      if (ha < 1e-6 || hb < 1e-6) return 0.0;
      const double fa = std::atan2(path_[i][1] - path_[i - 1][1], path_[i][0] - path_[i - 1][0]);
      const double fb = std::atan2(path_[i + 1][1] - path_[i][1], path_[i + 1][0] - path_[i][0]);
      return s.dir * wrap(fb - fa) / (0.5 * (ha + hb));
    };
    for (size_t i = s.begin + 1; i <= s.end; ++i) {
      const bool k0 = i - 1 > s.begin, k1 = i < s.end;
      kpiece_[i] = k0 && k1 ? 0.5 * (turn(i - 1) + turn(i)) : k0 ? turn(i - 1) : k1 ? turn(i) : 0.0;
    }
  }
}

// Nearest pose on the current segment: monotonic, and searched only within a window of arc length past the last one
// (as Nav2's max_robot_pose_search_dist), because a loop brings the path back beside itself and a pose there can be
// nearer than the robot's own place (a teardrop U-turn: its first and last poses run side by side). Between updates
// the robot gets ahead of its last nearest pose by one tick's travel, and on a new path by what it drove while the
// planner planned from an older pose, both under a lookahead at these speeds; twice the longest lookahead covers them
// and stays far shorter than any loop at the minimum turning radius (over pi R).
double RppController::nearestOnSegment(const nav_costmap::Pose2D& pose) {
  const Segment& s = segs_[seg_];
  nearest_ = std::clamp(nearest_, s.begin, s.end);
  const double window = 2.0 * std::max(p_.max_lookahead_dist, p_.lookahead_dist);
  double best = 1e18, arc = 0;
  for (size_t i = nearest_, from = nearest_; i <= s.end; ++i) {
    if (i > from && (arc += hop(i)) > window) break;
    const double d = std::hypot(path_[i][0] - pose.x, path_[i][1] - pose.y);
    if (d < best) { best = d; nearest_ = i; }
  }
  return best;
}

bool RppController::pastSegmentEnd(const nav_costmap::Pose2D& pose) const {
  const Segment& s = segs_[seg_];
  if (nearest_ != s.end) return false;
  const auto& e = path_[s.end];
  for (size_t j = s.end; j-- > s.begin;) {  // the path's direction into the end (repeated poses skipped)
    const double tx = e[0] - path_[j][0], ty = e[1] - path_[j][1];
    if (std::hypot(tx, ty) > 1e-6) return (pose.x - e[0]) * tx + (pose.y - e[1]) * ty > 0.0;
  }
  return false;
}

const char* RppController::trackSegments(double t, const nav_costmap::Pose2D& pose) {
  if (path_.size() < 2 || segs_.empty()) return nullptr;
  for (;;) {
    nearestOnSegment(pose);
    const Segment& s = segs_[seg_];
    const bool past = pastSegmentEnd(pose);
    if (seg_ + 1 == segs_.size()) return past ? "overshot" : nullptr;  // the goal checker ends the last segment
    if (!past && !cusp_latched_ && std::hypot(path_[s.end][0] - pose.x, path_[s.end][1] - pose.y) > p_.cusp_tolerance)
      return nullptr;
    if (p_.cusp_latch) cusp_latched_ = true;
    if (!dwelt(t)) return "cusp_stop";
    if (p_.replan_at_cusp) {
      // stopped at a cusp within the goal tolerance (xy to the path's end, the goal's heading): the goal is reached,
      // even though the path would go on (a multi-point turn can pass through the goal pose)
      const auto& g = path_.back();
      if (std::hypot(g[0] - pose.x, g[1] - pose.y) <= p_.xy_goal_tolerance && requestedGoalReached(pose) &&
          (!gyaw_ || std::fabs(wrap(*gyaw_ - pose.yaw)) <= p_.yaw_goal_tolerance))
        return "at_goal";
      if (wantReplan(pose)) { requestReplan(t, "cusp"); return "replan_wait"; }
    }
    // stopped long enough at the cusp: the next segment, or past it at once if the robot already is at its end
    ++seg_; nearest_ = segs_[seg_].begin; cusp_latched_ = false;
  }
}

// The planner's path ends on its grid (or at a snapped goal), so its end can be centimetres from the requested goal.
// Legacy goals succeed at the path end (Nav2 end_pose_); an SDK goal's reported final pose must also be within the
// tolerance of the requested goal, because that is what the SDK verifies (P4B shakedown 3).
bool RppController::requestedGoalReached(const nav_costmap::Pose2D& pose) const {
  return execution_.empty() || std::hypot(gx_ - pose.x, gy_ - pose.y) <= p_.xy_goal_tolerance;
}

double RppController::lookahead(double v_meas) const {
  return p_.use_velocity_scaled_lookahead_dist
             ? std::clamp(std::fabs(v_meas) * p_.lookahead_time, p_.min_lookahead_dist, p_.max_lookahead_dist)
             : p_.lookahead_dist;
}

// The goal checker looks at the path's end only from the last segment, and only once the robot's nearest pose is
// within a lookahead of that end along the path: a U-turn path ends where the robot starts, after several segments or
// after one loop. A robot within xy_goal_tolerance of the end has its nearest pose within one resample step (0.10 m)
// of it, well inside min_lookahead_dist; no path yet: not armed.
bool RppController::goalCheckArmed(double v_meas) const {
  if (path_.empty() || seg_ + 1 < segs_.size()) return false;
  double arc = 0;
  for (size_t i = nearest_ + 1; i < path_.size(); ++i) arc += hop(i);
  return arc <= std::max(p_.xy_goal_tolerance, lookahead(v_meas));
}

void RppController::noteCommand(double t, double v) {
  if (v != 0.0) { last_dir_ = v < 0 ? -1 : 1; zero_since_.reset(); }
  else if (!zero_since_) zero_since_ = t;
}

void RppController::cancel(double, const std::string& reason, const std::string& goal_id, const nlohmann::json& execution) {
  if (!execution.empty()) execution_goals_.retire(goal_id,execution);
  if (!execution_.empty()) { if (!dora_nav::execution::scoped_cancel(id_,execution_,goal_id,execution)) return; }
  else if (!execution.empty()) return;
  if (!goal_id.empty() && !sameGoal(id_, goal_id)) return;  // a cancel of an earlier goal: not this one
  if (state_ == "ACTIVE") end("CANCELED", reason);
}

bool sameGoal(const std::string& id, const std::string& goal_id) {
  if (id.empty() || goal_id.empty()) return false;
  if (id == goal_id) return true;
  const size_t n = goal_id.size();
  if (id.size() <= n + 2 || id.compare(0, n, goal_id) != 0 || id.compare(n, 2, "-r") != 0) return false;
  return std::all_of(id.begin() + static_cast<long>(n) + 2, id.end(), [](char ch) { return ch >= '0' && ch <= '9'; });
}

void RppController::onScan(double t, const nav_costmap::LaserScan& scan) {
  scan_t_ = t;
  scan_pts_ = nav_costmap::scanToPoints(scan);
  if (self_filter_)  // the robot's own body (ControllerParams::self_filter)
    scan_pts_.erase(std::remove_if(scan_pts_.begin(), scan_pts_.end(),
                                   [&](const std::array<double, 2>& q) { return self_filter_->containsLocal(q[0], q[1]); }),
                    scan_pts_.end());
  in_zone_ = 0;
  if (stop_zone_)
    for (const auto& q : scan_pts_) in_zone_ += stop_zone_->containsLocal(q[0], q[1]) ? 1 : 0;
}

RppController::Command RppController::followSegment(double t, const nav_costmap::Pose2D& pose, double v_meas) {
  const Segment& seg = segs_[seg_];
  if (last_dir_ != 0 && seg.dir != last_dir_ && !dwelt(t)) return {0.0, 0.0, "cusp_stop", false};  // stop before turning back
  const double best = nearestOnSegment(pose);
  const double L = lookahead(v_meas);
  size_t ci = seg.end;  // the carrot stops at the cusp
  bool inside = true;
  for (size_t i = nearest_; i <= seg.end; ++i)
    if (std::hypot(path_[i][0] - pose.x, path_[i][1] - pose.y) >= L) { ci = i; inside = false; break; }
  std::array<double, 2> carrot = path_[ci];
  if (inside && p_.carrot_extend) carrot = extendedCarrot(seg, pose, L);
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double dx = carrot[0] - pose.x, dy = carrot[1] - pose.y;
  const double cx = c * dx + s * dy, cy = -s * dx + c * dy;
  const double d2 = cx * cx + cy * cy;
  const double kappa = p_.feedback_tracking ? feedbackCurvature(seg, pose, v_meas)
                       : d2 > 1e-12 ? 2.0 * cy / d2 : 0.0;  // the same arc for either direction
  double speed = p_.desired_linear_vel;
  if (p_.use_regulated_linear_velocity_scaling && std::fabs(kappa) > 1e-9) {
    const double r = 1.0 / std::fabs(kappa);
    if (r < p_.regulated_linear_scaling_min_radius) speed = std::max(speed * r / p_.regulated_linear_scaling_min_radius, p_.regulated_linear_scaling_min_speed);
  }
  double remaining = best;  // to the end of the segment: slow into a cusp as into the goal
  for (size_t i = nearest_ + 1; i <= seg.end; ++i) remaining += hop(i);
  if (remaining < p_.approach_velocity_scaling_dist)
    speed = std::min(speed, std::max(speed * remaining / p_.approach_velocity_scaling_dist, p_.min_approach_linear_velocity));
  if (p_.min_linear_vel > 0.0) speed = std::max(speed, p_.min_linear_vel);
  speed = std::min(speed, seg.dir > 0 ? p_.desired_linear_vel : p_.max_reverse_vel);
  double v = seg.dir * std::max(speed, 0.0);
  double w = v * (p_.max_curvature > 0.0 ? std::clamp(kappa, -p_.max_curvature, p_.max_curvature) : kappa);
  if (p_.max_angular_vel > 0.0 && std::fabs(w) > p_.max_angular_vel) {  // slower on the same arc (steering angle)
    const double f = p_.max_angular_vel / std::fabs(w);
    v *= f; w *= f;
  }
  return {v, w, "follow", true};
}

// The whole rest of the segment lies within the lookahead: the carrot goes on past the segment's end along the path's
// direction into it, to where that line leaves the lookahead circle (Nav2 RPP: interpolate past the goal). The
// curvature then steers onto the end's heading instead of at the end point, and stays bounded as the robot nears it
// (2 * lateral / d^2 with d -> 0 made pose noise of a few cm swing the steering from lock to lock).
std::array<double, 2> RppController::extendedCarrot(const Segment& seg, const nav_costmap::Pose2D& pose, double L) const {
  const auto& e = path_[seg.end];
  for (size_t j = seg.end; j-- > seg.begin;) {
    double ux = e[0] - path_[j][0], uy = e[1] - path_[j][1];
    const double n = std::hypot(ux, uy);
    if (n <= 1e-6) continue;
    ux /= n; uy /= n;
    const double rx = e[0] - pose.x, ry = e[1] - pose.y;
    const double b = ux * rx + uy * ry, c = rx * rx + ry * ry - L * L;
    if (c >= 0) return e;  // the end is not inside the circle
    const double t = -b + std::sqrt(b * b - c);
    return {e[0] + t * ux, e[1] + t * uy};
  }
  return e;
}

// Rear-wheel feedback (ControllerParams::feedback_tracking) on the current segment. The path's heading at a pose is
// the direction of motion along it (the next pose minus this one), turned by pi on a reverse segment; its curvature
// dheading / ds with s along the heading (so a reverse segment's sign comes out right for w = v * curvature).
double RppController::feedbackCurvature(const Segment& seg, const nav_costmap::Pose2D& pose, double v_meas) const {
  if (seg.end <= seg.begin) return 0.0;
  const double dir = seg.dir;
  // the projection on the piece a -> a + 1 around nearest_ (the one before it while the robot has not reached it)
  size_t a = std::min(std::max(nearest_, seg.begin), seg.end - 1);
  auto along = [&](size_t i) {
    return (pose.x - path_[i][0]) * (path_[i + 1][0] - path_[i][0]) + (pose.y - path_[i][1]) * (path_[i + 1][1] - path_[i][1]);
  };
  if (a > seg.begin && along(a) < 0) --a;
  const double hx = path_[a + 1][0] - path_[a][0], hy = path_[a + 1][1] - path_[a][1], h = std::hypot(hx, hy);
  if (h < 1e-9) return 0.0;
  const double rx = pose.x - path_[a][0], ry = pose.y - path_[a][1];
  const double u = std::clamp((rx * hx + ry * hy) / h, 0.0, h);  // along the piece
  // the tangent along an arc piece turns through it: the chord's direction at its middle, +- half the turn at its ends
  const double phi = std::atan2(hy, hx) + dir * (a + 1 < kpiece_.size() ? kpiece_[a + 1] : 0.0) * (u - 0.5 * h);
  const double th_ref = dir > 0 ? phi : phi + M_PI;
  const double e = -std::sin(th_ref) * rx + std::cos(th_ref) * ry;  // left of the heading: +
  const double th_e = wrap(pose.yaw - th_ref);
  // feedforward: the path's curvature preview ahead of the projection (the steering takes time to get there)
  double rem = u + std::max(0.0, std::fabs(v_meas) * p_.feedback_preview_s);
  size_t i = a + 1;
  while (i < seg.end && rem > hop(i)) { rem -= hop(i); ++i; }
  const double k_ff = i < kpiece_.size() ? kpiece_[i] : 0.0;
  const double sinc = std::fabs(th_e) > 1e-6 ? std::sin(th_e) / th_e : 1.0;
  const double den = 1.0 - k_ff * e;
  return k_ff * std::cos(th_e) / (std::fabs(den) > 0.2 ? den : 0.2) - p_.feedback_k_heading * dir * th_e -
         p_.feedback_k_lateral * sinc * e;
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
  o.execution=execution_;
  auto finish = [&](const char* why) {
    o.v = 0; o.w = 0; o.why = why; o.events.insert(o.events.end(), events_.begin(), events_.end()); events_.clear();
    noteCommand(t, 0.0); o.replan = replan_out_; replan_out_.reset(); return o;
  };
  if (std::fabs(v_meas) < p_.cusp_standstill_vel) { if (!still_since_) still_since_ = t; } else still_since_.reset();
  if (state_ != "ACTIVE") return finish(state_ == "IDLE" ? "idle" : "done");
  if (p_.pose_timeout_s > 0 && pose_t && t - *pose_t > p_.pose_timeout_s) {
    if (p_.plan_input != "legacy") plans_.invalidate();
    return finish("stale_pose");
  }
  if (p_.plan_input != "legacy") {
    if (!plans_.ready(t, p_, id_, execution_, gx_, gy_)) {
      path_.clear();
      xy_latched_ = false;
      anchor_.reset();
      return finish("awaiting_plan");
    }
    if (installed_plan_ != plans_.id() || path_.empty()) {
      installed_plan_ = plans_.id();
      xy_latched_ = false;
      setPath(plans_.since(), id_, plans_.points(), false, "", {}, -1, execution_);
    }
  }
  last_pose_ = pose;
  // progress checker (Nav2 SimpleProgressChecker); progress_heading_rad: also the heading error to the goal shrinking
  // by that much
  const double herr = gyaw_ ? std::fabs(wrap(*gyaw_ - pose.yaw)) : 0.0;
  const bool turned = p_.progress_heading_rad > 0 && anchor_ && gyaw_ && anchor_herr_ - herr >= p_.progress_heading_rad;
  if (!anchor_ || turned || std::hypot(pose.x - anchor_->x, pose.y - anchor_->y) >= p_.progress_required_movement_radius) {
    anchor_ = pose; anchor_t_ = t; anchor_herr_ = herr;
  } else if (t - anchor_t_ > p_.progress_movement_time_allowance) {
    end("ABORTED", "no_progress");
    return finish("no_progress");
  }
  if (p_.scan_timeout_s > 0 && (!scan_t_ || t - *scan_t_ > p_.scan_timeout_s)) return finish("scan_stale");
  auto guarded = [&](double v, double w, const char* why) {
    if (p_.plan_input != "legacy") {
      double vmax = plans_.speed(nearest_);
      double wmax = p_.plan_input == "timed_v2" ? plans_.angularLimit() : p_.max_angular_vel;
      if (!execution_.empty()) {
        const auto& limits = execution_.at("limits");
        vmax = std::min(vmax, limits.at("linear_speed_m_s").get<double>());
        wmax = std::min(wmax, limits.at("angular_speed_rad_s").get<double>());
      }
      const double scale = std::min({1., v > 0 ? vmax/v : 1., w != 0 ? wmax/std::abs(w) : 1.});
      v *= scale;
      w *= scale;
    }
    if (stop_zone_ && in_zone_ > p_.stop_zone_max_points) return finish("collision_stop");  // Nav2: > max_points
    if (collisionAhead(v, w)) return finish("collision_ahead");
    o.v = p_.allow_reversing ? v : std::max(0.0, v); o.w = std::clamp(w, -p_.max_angular_vel, p_.max_angular_vel); o.why = why;
    o.events.insert(o.events.end(), events_.begin(), events_.end()); events_.clear();
    noteCommand(t, o.v);
    o.replan = replan_out_; replan_out_.reset();
    return o;
  };
  // Ackermann: waiting for the planner's answer to a replan request, stopped
  if (replan_) {
    if (t - replan_->t <= p_.replan_timeout_s) return finish("replan_wait");
    replanFailed();
    if (state_ != "ACTIVE") return finish("final_heading");
  }
  // Ackermann: the robot's place on its direction segment; at a cusp stop, dwell, then the next segment
  const char* hold = p_.allow_reversing ? trackSegments(t, pose) : nullptr;
  if (hold && std::string(hold) == "at_goal") { end("SUCCEEDED", ""); return finish("succeeded"); }
  // stateful goal checker (Nav2 SimpleGoalChecker); Ackermann: armed near the end of the last segment only
  const bool armed = !p_.allow_reversing || goalCheckArmed(v_meas);
  const double tx = path_.empty() ? gx_ : path_.back()[0], ty = path_.empty() ? gy_ : path_.back()[1];  // Nav2 end_pose_
  if (armed && !xy_latched_ && std::hypot(tx - pose.x, ty - pose.y) <= p_.xy_goal_tolerance && requestedGoalReached(pose))
    xy_latched_ = true;
  else if (xy_latched_ && !requestedGoalReached(pose)) xy_latched_ = false;  // an SDK goal never reports a pose outside
  if (xy_latched_) {
    if (!gyaw_) { end("SUCCEEDED", ""); return finish("succeeded"); }
    const double e = wrap(*gyaw_ - pose.yaw);
    if (std::fabs(e) <= p_.yaw_goal_tolerance) { end("SUCCEEDED", ""); return finish("succeeded"); }
    if (!p_.final_heading_in_place) {
      if (fh_replans_ < p_.final_heading_replans) {  // stop, then a new path from here
        if (!dwelt(t)) return finish("final_heading_stop");
        ++fh_replans_; xy_latched_ = false;
        requestReplan(t, "final_heading");
        return finish("replan_wait");
      }
      end("ABORTED", "final_heading"); return finish("final_heading");
    }
    return guarded(0.0, sgn(e) * std::min(p_.rotate_to_heading_angular_vel, std::max(p_.final_heading_min_angular_vel, p_.final_heading_gain * std::fabs(e))), "final_heading");
  }
  if (path_.size() < 2) return finish("no_path");
  if (p_.path_timeout_s > 0 && t - path_t_ > p_.path_timeout_s) return finish("stale_path");
  if (p_.allow_reversing) {
    if (hold) return finish(hold);
    const Command cmd = followSegment(t, pose, v_meas);
    return cmd.drive ? guarded(cmd.v, cmd.w, cmd.why) : finish(cmd.why);
  }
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
