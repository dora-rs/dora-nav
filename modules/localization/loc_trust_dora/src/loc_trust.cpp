#include "loc_trust.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace loc_trust_dora {
namespace {
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
double rad(double d) { return d * M_PI / 180.0; }
double upper_median(std::vector<double> v) { std::sort(v.begin(), v.end()); return v[v.size() / 2]; }   // Python v[n//2]
}  // namespace

Pose2 compose_map_odom(const Pose2& m, const Pose2& o) {
  const double yaw = wrap(m.yaw - o.yaw), c = std::cos(yaw), s = std::sin(yaw);
  return {m.x - (c * o.x - s * o.y), m.y - (s * o.x + c * o.y), yaw};
}

double robot_shift(const Pose2& a, const Pose2& b, const Pose2& ob) {
  const double ca = std::cos(a.yaw), sa = std::sin(a.yaw), cb = std::cos(b.yaw), sb = std::sin(b.yaw);
  return std::hypot((b.x + cb * ob.x - sb * ob.y) - (a.x + ca * ob.x - sa * ob.y),
                    (b.y + sb * ob.x + cb * ob.y) - (a.y + sa * ob.x + ca * ob.y));
}

LocTrust::LocTrust(TrustParams p)
    : p_(p), max_std_yaw_(rad(p.max_std_yaw_deg)), max_jump_rad_(rad(p.max_jump_deg)),
      max_jump_rad_rotating_(rad(p.max_jump_deg_rotating)), rotating_rate_(rad(p.rotating_rate_deg)),
      settle_rad_(rad(p.settle_deg)) {}

void LocTrust::start_converging() { converging_ = true; settle_.clear(); steady_since_.reset(); }

void LocTrust::on_initialpose(double t) {
  initial_t_ = t;
  mo_.clear(); oyaw_.clear(); raw_.clear(); settle_.clear();
  steady_since_.reset(); jump_t_.reset();
  converging_ = true;
}

void LocTrust::on_lio_health(double t, int code) { lio_ = std::array<double, 2>{t, static_cast<double>(code)}; }

void LocTrust::on_mcl_status(double t, int status, double match_ratio) {
  mcl_ = std::array<double, 3>{t, static_cast<double>(status), match_ratio};
}

void LocTrust::on_pose(double t, double std_x, double std_y, double std_yaw) {
  pose_ = std::array<double, 3>{t, std::max(std_x, std_y), std::abs(std_yaw)};
}

void LocTrust::on_map_odom(double t, double x, double y, double yaw, Pose2 ob) {
  mo_last_t_ = t;
  raw_.push_back({x, y, yaw});
  while (static_cast<int>(raw_.size()) > p_.median_n) raw_.pop_front();
  std::vector<double> xs, ys, ss, cs;
  for (const auto& v : raw_) { xs.push_back(v[0]); ys.push_back(v[1]); ss.push_back(std::sin(v[2])); cs.push_back(std::cos(v[2])); }
  x = upper_median(xs); y = upper_median(ys); yaw = std::atan2(upper_median(ss), upper_median(cs));
  while (!mo_.empty() && t - mo_.front()[0] > p_.jump_window_s) mo_.pop_front();
  while (!oyaw_.empty() && t - oyaw_.front()[0] > p_.jump_window_s) oyaw_.pop_front();
  const Pose2 now{x, y, yaw};
  if (converging_) {
    bool moved = !steady_since_.has_value();
    for (const auto& s : settle_) {
      if (moved) break;
      moved = robot_shift({s[1], s[2], s[3]}, now, ob) > p_.settle_m || std::abs(wrap(yaw - s[3])) > settle_rad_;
    }
    if (moved) { settle_.clear(); steady_since_ = t; }
    settle_.push_back({t, x, y, yaw});
    if (t - *steady_since_ >= p_.settle_window_s - 1e-6) converging_ = false;
  } else {
    const double yaw_limit = peak_rate(t, ob.yaw) > rotating_rate_ ? max_jump_rad_rotating_ : max_jump_rad_;
    for (const auto& m : mo_) {
      if (robot_shift({m[1], m[2], m[3]}, now, ob) > p_.max_jump_m || std::abs(wrap(yaw - m[3])) > yaw_limit) {
        jump_t_ = t;
        break;
      }
    }
  }
  mo_.push_back({t, x, y, yaw});
  oyaw_.push_back({t, ob.yaw});
}

double LocTrust::peak_rate(double t, double oyaw_now) const {   // peak |odom yaw rate| (rad/s) over the jump window
  double peak = 0.0; bool has_prev = false; double pt = 0, py = 0;
  auto visit = [&](double ts, double oy) {
    if (has_prev && ts - pt > 1e-6) peak = std::max(peak, std::abs(wrap(oy - py)) / (ts - pt));
    pt = ts; py = oy; has_prev = true;
  };
  for (const auto& o : oyaw_) visit(o[0], o[1]);
  visit(t, oyaw_now);
  return peak;
}

std::pair<int, std::string> LocTrust::status(double t) {
  if (!initial_t_) return {NOT_LOCALIZED, "no_initialpose"};
  if (lio_ && static_cast<int>((*lio_)[1]) != NORMAL) return {NOT_LOCALIZED, "lio:" + std::to_string(static_cast<int>((*lio_)[1]))};
  const std::optional<double> stamps[] = {lio_ ? std::optional<double>((*lio_)[0]) : std::nullopt,
                                          mcl_ ? std::optional<double>((*mcl_)[0]) : std::nullopt,
                                          pose_ ? std::optional<double>((*pose_)[0]) : std::nullopt, mo_last_t_};
  for (const auto& s : stamps)
    if (!s || t - *s > p_.stale_s) return {NOT_LOCALIZED, "stale"};
  if (static_cast<int>((*mcl_)[1]) != NORMAL) return {NOT_LOCALIZED, "mcl_status"};
  if ((*mcl_)[2] < p_.min_match_ratio) return {NOT_LOCALIZED, "low_match"};
  if ((*pose_)[1] > p_.max_std_xy || (*pose_)[2] > max_std_yaw_) return {NOT_LOCALIZED, "large_std"};
  if (jump_t_) {
    if (t - *jump_t_ < p_.recover_s - 1e-9) return {NOT_LOCALIZED, "jump"};
    jump_t_.reset();   // after a jump, trust only returns once map->odom has settled again (final review I4)
    mo_.clear(); oyaw_.clear();
    start_converging();
  }
  if (converging_) return {NOT_LOCALIZED, "converging"};
  return {NORMAL, "ok"};
}

}  // namespace loc_trust_dora
