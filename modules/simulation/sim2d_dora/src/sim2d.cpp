#include "sim2d.h"

#include <algorithm>
#include <cmath>
#include <fstream>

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
  } catch (const std::exception& e) { err = path + ": " + e.what(); return false; }
  if (c.footprint.size() < 3) { err = path + ": footprint needs >= 3 vertices"; return false; }
  return true;
}

Sim2D::Sim2D(SimConfig cfg, const nav_costmap::OccupancyGrid& map)
    : cfg_(std::move(cfg)), grid_(map), fp_(cfg_.footprint), pose_(cfg_.start) {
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

void Sim2D::setCmd(double t, double v, double w) { cmd_t_ = t; cmd_v_ = v; cmd_w_ = w; }

void Sim2D::step(double t) {
  if (!started_) {
    started_ = true; last_t_ = t;
    refreshBoxes(t); checkCollision();
    return;
  }
  const double dt = t - last_t_;
  if (dt <= 0) return;
  last_t_ = t;
  const bool fresh = t - cmd_t_ <= cfg_.cmd_timeout_s + 1e-9;
  v_ = fresh ? cmd_v_ : 0.0; w_ = fresh ? cmd_w_ : 0.0;
  if (cfg_.kinematics.type == "ackermann") {  // bicycle: steering angle from (v, w), clamped; no turn in place
    if (std::fabs(v_) < 1e-6) { w_ = 0.0; }
    else {
      const double L = cfg_.kinematics.wheelbase, dmax = cfg_.kinematics.max_steering_angle;
      const double delta = std::clamp(std::atan(L * w_ / v_), -dmax, dmax);
      w_ = v_ * std::tan(delta) / L;
    }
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
  return nav_costmap::cloudToScan(t, pts.data(), pts.size() / 4, p);
}

}  // namespace sim2d_dora
