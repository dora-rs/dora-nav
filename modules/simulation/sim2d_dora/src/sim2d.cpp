#include "sim2d.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <cstring>
#include <initializer_list>
#include <limits>

#include <nlohmann/json.hpp>

namespace sim2d_dora {

using nav_costmap::Footprint;
using nav_costmap::LaserScan;
using nav_costmap::Pose2D;

namespace {
constexpr double kDeg = M_PI / 180.0;
std::array<double, 2> xy(const nlohmann::json& a) { return {a.at(0).get<double>(), a.at(1).get<double>()}; }
}  // namespace

bool loadSimConfig(const std::string& path, SimConfig& c, std::string& err) {
  std::ifstream f(path);
  if (!f) { err = "cannot open " + path; return false; }
  try {
    nlohmann::json j; f >> j;
    c.map_yaml = j.at("map_yaml").get<std::string>();
    if (j.contains("start")) c.start = {j["start"].at(0).get<double>(), j["start"].at(1).get<double>(), j["start"].at(2).get<double>() * kDeg};
    if (j.contains("footprint")) { c.footprint.clear(); for (const auto& v : j["footprint"]) c.footprint.push_back(xy(v)); }
    if (j.contains("sensor_xy")) c.sensor_xy = xy(j["sensor_xy"]);
    c.cmd_timeout_s = j.value("cmd_timeout_s", c.cmd_timeout_s);
    c.dt = j.value("dt", c.dt);
    for (const auto& cp : j.value("clear_polygons", nlohmann::json::array())) {
      const auto& p = cp.at("pose");
      const double px = p.at(0).get<double>(), py = p.at(1).get<double>(), pyaw = p.at(2).get<double>() * kDeg;
      std::vector<std::array<double, 2>> poly;
      for (const auto& v : cp.at("polygon")) {
        const auto l = xy(v);
        poly.push_back({px + std::cos(pyaw) * l[0] - std::sin(pyaw) * l[1], py + std::sin(pyaw) * l[0] + std::cos(pyaw) * l[1]});
      }
      c.clear_polygons.push_back(poly);
    }
    for (const auto& d : j.value("clear_discs", nlohmann::json::array()))
      c.clear_discs.push_back({d.at("x").get<double>(), d.at("y").get<double>(), d.at("r").get<double>()});
    for (const auto& b : j.value("boxes", nlohmann::json::array())) {
      Box x;
      x.x = b.at("x"); x.y = b.at("y"); x.w = b.at("w"); x.h = b.at("h");
      x.yaw = b.value("yaw_deg", 0.0) * kDeg; x.t_on = b.value("t_on", 0.0); x.t_off = b.value("t_off", 1e18);
      x.trigger_dist = b.value("trigger_dist", 0.0);
      c.boxes.push_back(x);
    }
    if (j.contains("scan")) {
      const auto& s = j["scan"];
      c.scan.z_min = s.value("z_min", c.scan.z_min); c.scan.z_max = s.value("z_max", c.scan.z_max);
      c.scan.range_min = s.value("range_min", c.scan.range_min); c.scan.range_max = s.value("range_max", c.scan.range_max);
      c.scan.angle_min = s.value("angle_min", c.scan.angle_min); c.scan.angle_max = s.value("angle_max", c.scan.angle_max);
      c.scan.increment = s.value("increment", c.scan.increment);
      if (s.contains("self_filter")) {
        c.scan.self_filter.clear();
        for (const auto& v : s["self_filter"]) c.scan.self_filter.push_back(xy(v));
        if (c.scan.self_filter.size() < 3) { err = path + ": scan.self_filter needs >= 3 vertices"; return false; }
      }
    }
    if (j.contains("kinematics")) {
      const auto& k = j["kinematics"];
      c.kinematics.type = k.value("type", std::string("differential"));
      if (c.kinematics.type == "ackermann") {
        c.kinematics.wheelbase = k.value("wheelbase", 0.0);
        c.kinematics.max_steering_angle = k.value("max_steering_angle", 0.0);
        if (!(c.kinematics.wheelbase > 0)) { err = path + ": kinematics.wheelbase must be > 0"; return false; }
        if (!(c.kinematics.max_steering_angle > 0 && c.kinematics.max_steering_angle < M_PI / 2)) {
          err = path + ": kinematics.max_steering_angle must be in (0, pi/2)"; return false;
        }
      } else if (c.kinematics.type != "differential") {
        err = path + ": kinematics.type must be \"differential\" or \"ackermann\", got \"" + c.kinematics.type + "\""; return false;
      }
    }
    auto known = [&](const nlohmann::json& g, const char* group, std::initializer_list<const char*> keys) {
      if (!g.is_object()) { err = path + ": " + group + " must be an object"; return false; }
      for (auto it = g.begin(); it != g.end(); ++it) {
        if (std::find_if(keys.begin(), keys.end(), [&](const char* k) { return it.key() == k; }) == keys.end()) {
          err = path + ": " + group + "." + it.key() + ": unknown key"; return false;
        }
      }
      return true;
    };
    if (j.contains("actuator")) {
      const auto& a = j["actuator"];
      if (!known(a, "actuator", {"latency_s", "start_delay_s", "accel", "decel", "steer_rate", "steer_zero_at_stop", "v_gain"})) return false;
      auto& o = c.actuator;
      o.latency_s = a.value("latency_s", o.latency_s); o.start_delay_s = a.value("start_delay_s", o.start_delay_s);
      o.accel = a.value("accel", o.accel); o.decel = a.value("decel", o.decel); o.steer_rate = a.value("steer_rate", o.steer_rate);
      o.v_gain = a.value("v_gain", o.v_gain); o.steer_zero_at_stop = a.value("steer_zero_at_stop", o.steer_zero_at_stop);
      if (!(o.latency_s >= 0 && o.start_delay_s >= 0 && o.accel >= 0 && o.decel >= 0 && o.steer_rate >= 0 && o.v_gain > 0)) {
        err = path + ": actuator: values must be >= 0 and v_gain > 0"; return false;
      }
    }
    if (j.contains("pose_error")) {
      const auto& a = j["pose_error"];
      if (!known(a, "pose_error", {"white_xy", "white_yaw", "drift_xy", "drift_yaw", "tau_s", "seed"})) return false;
      auto& o = c.pose_error;
      o.white_xy = a.value("white_xy", o.white_xy); o.white_yaw = a.value("white_yaw", o.white_yaw);
      o.drift_xy = a.value("drift_xy", o.drift_xy); o.drift_yaw = a.value("drift_yaw", o.drift_yaw);
      o.tau_s = a.value("tau_s", o.tau_s); o.seed = a.value("seed", o.seed);
      if (!(o.white_xy >= 0 && o.white_yaw >= 0 && o.drift_xy >= 0 && o.drift_yaw >= 0 && o.tau_s > 0)) {
        err = path + ": pose_error: values must be >= 0 and tau_s > 0"; return false;
      }
    }
    if (j.contains("scan_sensor")) {
      const auto& a = j["scan_sensor"];
      if (!known(a, "scan_sensor", {"mount", "n", "range_min", "range_max", "noise_sigma", "dropout", "period_ticks"})) return false;
      if (!a.contains("mount") || !a["mount"].is_array() || a["mount"].size() != 3) {
        err = path + ": scan_sensor.mount: expected [x, y, yaw_deg]"; return false;
      }
      auto& o = c.scan_sensor;
      o.enabled = true;
      o.mount = {a["mount"].at(0).get<double>(), a["mount"].at(1).get<double>(), a["mount"].at(2).get<double>() * kDeg};
      o.n = a.value("n", o.n); o.range_min = a.value("range_min", o.range_min); o.range_max = a.value("range_max", o.range_max);
      o.noise_sigma = a.value("noise_sigma", o.noise_sigma); o.period_ticks = a.value("period_ticks", o.period_ticks);
      o.dropout = a.value("dropout", o.dropout);
      if (!(o.n >= 1 && o.range_min >= 0 && o.range_min < o.range_max && o.noise_sigma >= 0 && o.period_ticks >= 1 &&
            o.dropout >= 0 && o.dropout < 1)) {
        err = path + ": scan_sensor: needs n >= 1, 0 <= range_min < range_max, noise_sigma >= 0, period_ticks >= 1, "
              "0 <= dropout < 1";
        return false;
      }
    }
    if (j.contains("odom")) {
      const auto& a = j["odom"];
      if (!known(a, "odom", {"w_gain", "sigma_v", "sigma_w", "seed"})) return false;
      auto& o = c.odom;
      o.enabled = true;
      o.w_gain = a.value("w_gain", o.w_gain); o.sigma_v = a.value("sigma_v", o.sigma_v);
      o.sigma_w = a.value("sigma_w", o.sigma_w); o.seed = a.value("seed", o.seed);
      if (!(o.w_gain > 0 && o.sigma_v >= 0 && o.sigma_w >= 0)) {
        err = path + ": odom: needs w_gain > 0 and sigma_v, sigma_w >= 0"; return false;
      }
    }
    if (j.contains("self_points")) {
      const auto& a = j["self_points"];
      if (!known(a, "self_points", {"points", "dropout"})) return false;
      auto& o = c.self_points;
      o.points.clear();
      for (const auto& v : a.at("points")) o.points.push_back(xy(v));
      o.dropout = a.value("dropout", o.dropout);
      if (o.points.empty() || !(o.dropout >= 0 && o.dropout < 1)) {
        err = path + ": self_points: needs >= 1 point and 0 <= dropout < 1"; return false;
      }
    }
  } catch (const std::exception& e) { err = path + ": " + e.what(); return false; }
  if (c.footprint.size() < 3) { err = path + ": footprint needs >= 3 vertices"; return false; }
  return true;
}

bool SimConfig::Actuator::active() const {
  return latency_s > 0 || start_delay_s > 0 || accel > 0 || decel > 0 || steer_rate > 0 || v_gain != 1.0 || steer_zero_at_stop;
}

bool SimConfig::PoseError::active() const { return white_xy > 0 || white_yaw > 0 || drift_xy > 0 || drift_yaw > 0; }

Sim2D::Sim2D(SimConfig cfg, const nav_costmap::OccupancyGrid& map)
    : cfg_(std::move(cfg)), grid_(map), fp_(cfg_.footprint), pose_(cfg_.start), rng_(cfg_.pose_error.seed),
      self_rng_(cfg_.pose_error.seed ^ 0x5e1f0001u), sensor_rng_(cfg_.pose_error.seed + 7) {
  const size_t n = static_cast<size_t>(grid_.width) * grid_.height;
  static_.assign(n, 0); box_.assign(n, 0); box_on_.assign(cfg_.boxes.size(), false); triggered_.assign(cfg_.boxes.size(), false);
  std::vector<Footprint> clear;
  for (const auto& p : cfg_.clear_polygons) clear.emplace_back(p);
  for (int y = 0; y < grid_.height; ++y)
    for (int x = 0; x < grid_.width; ++x) {
      if (grid_.at(x, y) != 100) continue;
      const double wx = grid_.origin_x + (x + 0.5) * grid_.resolution, wy = grid_.origin_y + (y + 0.5) * grid_.resolution;
      const double half_diag = grid_.resolution * std::sqrt(0.5);  // a cell overlaps a shape within this of its centre
      bool cleared = false;
      for (const auto& c : clear) cleared = cleared || c.distanceLocal(wx, wy) <= half_diag;
      for (const auto& d : cfg_.clear_discs) cleared = cleared || std::hypot(wx - d[0], wy - d[1]) <= d[2] + half_diag;
      if (!cleared) static_[static_cast<size_t>(y) * grid_.width + x] = 1;
    }
}

bool Sim2D::worldCell(int cx, int cy) const {
  if (cx < 0 || cy < 0 || cx >= grid_.width || cy >= grid_.height) return false;
  const size_t i = static_cast<size_t>(cy) * grid_.width + cx;
  return static_[i] || box_[i];
}

void Sim2D::refreshBoxes(double t) {
  bool changed = false;
  for (size_t k = 0; k < cfg_.boxes.size(); ++k) {
    const Box& b = cfg_.boxes[k];
    if (b.trigger_dist > 0 && !triggered_[k] && std::hypot(pose_.x - b.x, pose_.y - b.y) < b.trigger_dist) triggered_[k] = true;
    const bool on = t >= b.t_on && t < b.t_off && (b.trigger_dist <= 0 || triggered_[k]);
    changed = changed || on != box_on_[k];
    box_on_[k] = on;
  }
  if (!changed) return;
  std::fill(box_.begin(), box_.end(), 0);
  const double r = grid_.resolution;
  for (size_t k = 0; k < cfg_.boxes.size(); ++k) {
    if (!box_on_[k]) continue;
    const Box& b = cfg_.boxes[k];
    const Footprint rect({{b.w / 2, b.h / 2}, {b.w / 2, -b.h / 2}, {-b.w / 2, -b.h / 2}, {-b.w / 2, b.h / 2}});
    const double R = std::hypot(b.w, b.h) / 2 + r;
    const int x0 = static_cast<int>(std::floor((b.x - R - grid_.origin_x) / r)), x1 = static_cast<int>(std::floor((b.x + R - grid_.origin_x) / r));
    const int y0 = static_cast<int>(std::floor((b.y - R - grid_.origin_y) / r)), y1 = static_cast<int>(std::floor((b.y + R - grid_.origin_y) / r));
    for (int y = std::max(0, y0); y <= std::min(grid_.height - 1, y1); ++y)
      for (int x = std::max(0, x0); x <= std::min(grid_.width - 1, x1); ++x) {
        const double wx = grid_.origin_x + (x + 0.5) * r, wy = grid_.origin_y + (y + 0.5) * r;
        if (rect.contains(Pose2D{b.x, b.y, b.yaw}, wx, wy)) box_[static_cast<size_t>(y) * grid_.width + x] = 1;
      }
  }
}

void Sim2D::checkCollision() {
  const double r = grid_.resolution, window = 1.0;
  const int cx = static_cast<int>(std::floor((pose_.x - grid_.origin_x) / r)), cy = static_cast<int>(std::floor((pose_.y - grid_.origin_y) / r));
  const int W = static_cast<int>(std::ceil(window / r));
  bool hit = false;
  clearance_ = window;
  for (int y = cy - W; y <= cy + W; ++y)
    for (int x = cx - W; x <= cx + W; ++x) {
      if (!worldCell(x, y)) continue;
      const double wx = grid_.origin_x + (x + 0.5) * r, wy = grid_.origin_y + (y + 0.5) * r;
      const double d = fp_.distance(pose_, wx, wy);
      if (d == 0.0) hit = true;
      clearance_ = std::min(clearance_, d);
    }
  if (hit) ++collisions_;
  min_clearance_ = std::min(min_clearance_, clearance_);
}

void Sim2D::setCmd(double t, double v, double w) {
  cmd_t_ = t; cmd_v_ = v; cmd_w_ = w;
  if (cfg_.actuator.latency_s > 0) cmd_q_.push_back({t, v, w});
}

nav_costmap::Pose2D Sim2D::measuredPose() {
  const auto& e = cfg_.pose_error;
  if (!e.active()) return pose_;
  const double x = pose_.x + ex_ + e.white_xy * n01_(rng_), y = pose_.y + ey_ + e.white_xy * n01_(rng_);
  const double yaw = pose_.yaw + eyaw_ + e.white_yaw * n01_(rng_);
  return {x, y, std::atan2(std::sin(yaw), std::cos(yaw))};
}

void Sim2D::step(double t) {
  if (!started_) {
    started_ = true; last_t_ = t;
    refreshBoxes(t); checkCollision();
    return;
  }
  const double dt = t - last_t_;
  if (dt <= 0) return;
  last_t_ = t;
  const auto& A = cfg_.actuator;
  double cv = cmd_v_, cw = cmd_w_, ct = cmd_t_;
  if (A.latency_s > 0) {  // the command in force latency_s ago
    while (cmd_q_.size() > 1 && cmd_q_[1][0] <= t - A.latency_s) cmd_q_.pop_front();
    if (!cmd_q_.empty() && cmd_q_[0][0] <= t - A.latency_s) { ct = cmd_q_[0][0] + A.latency_s; cv = cmd_q_[0][1]; cw = cmd_q_[0][2]; }
    else { ct = -1e18; cv = cw = 0.0; }
  }
  const bool fresh = t - ct <= cfg_.cmd_timeout_s + 1e-9;
  const bool ack = cfg_.kinematics.type == "ackermann";
  if (!A.active()) {
    v_ = fresh ? cv : 0.0; w_ = fresh ? cw : 0.0;
    if (ack) {  // bicycle: steering angle from (v, w), clamped; no turn in place
      if (std::fabs(v_) < 1e-6) { w_ = 0.0; }
      else {
        const double L = cfg_.kinematics.wheelbase, dmax = cfg_.kinematics.max_steering_angle;
        const double delta = std::clamp(std::atan(L * w_ / v_), -dmax, dmax);
        w_ = v_ * std::tan(delta) / L;
      }
    }
  } else {  // the actuator model (SimConfig::Actuator)
    if (!fresh) cv = cw = 0.0;
    if (std::fabs(cv) < 1e-6) cv = 0.0;
    double vt = cv * A.v_gain;
    if (ack) {
      const double L = cfg_.kinematics.wheelbase, dmax = cfg_.kinematics.max_steering_angle;
      double target = delta_;
      if (cv != 0.0) target = std::clamp(std::atan(L * cw / cv), -dmax, dmax);
      else if (A.steer_zero_at_stop) target = 0.0;
      delta_ = A.steer_rate > 0 ? delta_ + std::clamp(target - delta_, -A.steer_rate * dt, A.steer_rate * dt) : target;
    }
    const bool at_rest = std::fabs(v_) < 1e-4;
    if (vt == 0.0 || !at_rest) moving_req_since_ = -1;
    else if (moving_req_since_ < 0) moving_req_since_ = t - dt;  // at rest, asked to move: the start delay runs
    double vg = vt;
    if (at_rest && vt != 0.0 && t - moving_req_since_ < A.start_delay_s - 1e-9) vg = 0.0;  // from rest: start delay
    if (v_ * vg < 0) vg = 0.0;                                                               // through 0 before reversing
    const double lim = std::fabs(vg) > std::fabs(v_) ? A.accel : A.decel;
    v_ = lim > 0 ? v_ + std::clamp(vg - v_, -lim * dt, lim * dt) : vg;
    if (std::fabs(v_) < 1e-4 && vg == 0.0) v_ = 0.0;
    if (ack) w_ = v_ * std::tan(delta_) / cfg_.kinematics.wheelbase;
    else w_ = cv != 0.0 ? v_ * cw / cv : cw;  // differential: the commanded curvature (a turn in place as commanded)
  }
  const auto& e = cfg_.pose_error;
  if (e.drift_xy > 0 || e.drift_yaw > 0) {  // AR(1) localisation drift, advanced only while the base moves
    const double m = std::min(1.0, std::fabs(v_) / 0.1), k = std::sqrt(2 * dt / e.tau_s) * m, f = 1 - m * dt / e.tau_s;
    ex_ = f * ex_ + e.drift_xy * k * n01_(rng_); ey_ = f * ey_ + e.drift_xy * k * n01_(rng_);
    eyaw_ = f * eyaw_ + e.drift_yaw * k * n01_(rng_);
  }
  if (std::fabs(w_) < 1e-9) {
    pose_.x += v_ * dt * std::cos(pose_.yaw); pose_.y += v_ * dt * std::sin(pose_.yaw);
  } else {  // exact arc
    const double y1 = pose_.yaw + w_ * dt;
    pose_.x += v_ / w_ * (std::sin(y1) - std::sin(pose_.yaw));
    pose_.y -= v_ / w_ * (std::cos(y1) - std::cos(pose_.yaw));
    pose_.yaw = std::atan2(std::sin(y1), std::cos(y1));
  }
  refreshBoxes(t); checkCollision();
}

LaserScan Sim2D::scan(double t) const {
  const double c = std::cos(pose_.yaw), s = std::sin(pose_.yaw), r = grid_.resolution;
  const double sx = pose_.x + c * cfg_.sensor_xy[0] - s * cfg_.sensor_xy[1], sy = pose_.y + s * cfg_.sensor_xy[0] + c * cfg_.sensor_xy[1];
  const auto& p = cfg_.scan;
  const int n = static_cast<int>(std::ceil((p.angle_max - p.angle_min) / p.increment));
  std::vector<float> pts;
  pts.reserve(static_cast<size_t>(n) * 4);
  for (int i = 0; i < n; ++i) {
    const double a = pose_.yaw + p.angle_min + (i + 0.5) * p.increment, dx = std::cos(a), dy = std::sin(a);
    for (double d = 0.0; d <= p.range_max; d += r / 2) {
      const double wx = sx + d * dx, wy = sy + d * dy;
      if (!worldCell(static_cast<int>(std::floor((wx - grid_.origin_x) / r)), static_cast<int>(std::floor((wy - grid_.origin_y) / r)))) continue;
      const double bx = c * (wx - pose_.x) + s * (wy - pose_.y), by = -s * (wx - pose_.x) + c * (wy - pose_.y);
      pts.insert(pts.end(), {static_cast<float>(bx), static_cast<float>(by), 0.3f, 0.0f});
      break;
    }
  }
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  for (const auto& b : cfg_.self_points.points) {  // the robot's own body (SimConfig::self_points)
    if (cfg_.self_points.dropout > 0 && u01(self_rng_) < cfg_.self_points.dropout) continue;
    pts.insert(pts.end(), {static_cast<float>(b[0]), static_cast<float>(b[1]), 0.3f, 0.0f});
  }
  return nav_costmap::cloudToScan(t, pts.data(), pts.size() / 4, p);
}

WheelOdom::WheelOdom(OdomConfig cfg) : cfg_(cfg), rng_(cfg.seed) {}

void WheelOdom::step(double dt, double v_true, double w_true) {
  v_ = v_true + cfg_.sigma_v * n01_(rng_);
  w_ = cfg_.w_gain * w_true + cfg_.sigma_w * n01_(rng_);
  if (dt <= 0) return;
  if (std::fabs(w_) < 1e-9) {
    pose_.x += v_ * dt * std::cos(pose_.yaw); pose_.y += v_ * dt * std::sin(pose_.yaw);
  } else {  // exact arc
    const double y1 = pose_.yaw + w_ * dt;
    pose_.x += v_ / w_ * (std::sin(y1) - std::sin(pose_.yaw));
    pose_.y -= v_ / w_ * (std::cos(y1) - std::cos(pose_.yaw));
    pose_.yaw = std::atan2(std::sin(y1), std::cos(y1));
  }
}

SensorScan Sim2D::scanSensor(double stamp_mono) const {
  const auto& m = cfg_.scan_sensor;
  const double c = std::cos(pose_.yaw), s = std::sin(pose_.yaw), r = grid_.resolution;
  const double sx = pose_.x + c * m.mount[0] - s * m.mount[1], sy = pose_.y + s * m.mount[0] + c * m.mount[1];
  SensorScan out;
  out.stamp = stamp_mono; out.scan_time = 0.0;   // the sweep's duration: every ray at stamp (not the period)
  const double inc = 2 * M_PI / m.n;
  out.angle_min = static_cast<float>(-M_PI); out.angle_increment = static_cast<float>(inc);
  out.time_increment = 0.0f;   // every ray is cast at this one pose: they share the stamp (no motion to undo)
  out.range_min = static_cast<float>(m.range_min); out.range_max = static_cast<float>(m.range_max);
  out.ranges.assign(static_cast<size_t>(m.n), std::numeric_limits<float>::infinity());
  std::normal_distribution<double> noise(0.0, m.noise_sigma > 0 ? m.noise_sigma : 1.0);
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  for (int i = 0; i < m.n; ++i) {
    const double a = pose_.yaw + m.mount[2] - M_PI + i * inc, dx = std::cos(a), dy = std::sin(a);
    for (double d = 0.0; d <= m.range_max; d += r / 2) {
      const double wx = sx + d * dx, wy = sy + d * dy;
      if (!worldCell(static_cast<int>(std::floor((wx - grid_.origin_x) / r)), static_cast<int>(std::floor((wy - grid_.origin_y) / r)))) continue;
      const double range = m.noise_sigma > 0 ? d + noise(sensor_rng_) : d;
      // the noise is drawn first, the dropout after it: with dropout 0 the scan is the one without the key, bit for bit
      const bool dropped = m.dropout > 0 && u01(sensor_rng_) < m.dropout;
      if (!dropped && range >= m.range_min && range <= m.range_max) out.ranges[static_cast<size_t>(i)] = static_cast<float>(range);
      break;
    }
  }
  return out;
}

std::string serializeScanSensor(const SensorScan& s) {
  const uint32_t n = static_cast<uint32_t>(s.ranges.size());
  std::string b(40 + 4 * static_cast<size_t>(n), '\0');
  char* p = &b[0];
  std::memcpy(p, &s.stamp, 8); std::memcpy(p + 8, &s.scan_time, 8);
  const float f[5] = {s.angle_min, s.angle_increment, s.time_increment, s.range_min, s.range_max};
  std::memcpy(p + 16, f, 20); std::memcpy(p + 36, &n, 4);
  if (n) std::memcpy(p + 40, s.ranges.data(), 4 * static_cast<size_t>(n));
  return b;
}

}  // namespace sim2d_dora
