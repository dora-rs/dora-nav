#include "trust_node_core.h"

#include <cmath>

namespace loc_trust_dora {

TrustNodeCore::TrustNodeCore(TrustParams tp, LioParams lp, HdlSignalParams hp) : tp_(tp), lp_(lp), hp_(hp) { reset(); }

void TrustNodeCore::reset() {
  lt_ = std::make_unique<LocTrust>(tp_);
  lio_ = std::make_unique<LioHealth>(lp_);
  hdl_ = std::make_unique<HdlSignals>(hp_);
  odom_.clear();
  last_poll_t_.reset();
}

void TrustNodeCore::advance(double t) {
  if (!now_ || t > *now_) now_ = t;
}

void TrustNodeCore::onInitialPose(double t) {
  lt_->on_initialpose(now_ ? *now_ : t);   // the data clock, whatever clock stamped the message
}

void TrustNodeCore::onOdom(double t, const Pose2& p) {
  if (last_odom_t_ && (t < *last_odom_t_ || t - *last_odom_t_ > kRestartGapS)) {
    reset();
    now_ = t;   // a clock jump back moves the data clock back too
    ++restarts_;
  }
  last_odom_t_ = t;
  advance(t);
  odom_.emplace_back(t, p);
  while (odom_.size() > 2 && odom_.front().first < t - 2.0) odom_.pop_front();
  lio_->on_odom(t, p.x, p.y, p.yaw);
}

void TrustNodeCore::onCloud(double t) {
  if (!std::isfinite(t)) return;
  advance(t);
  lio_->on_scan(t);
}

void TrustNodeCore::onMapPose(double t, const std::string& status, std::optional<double> fitness, double std_xy,
                              double std_yaw_deg) {
  advance(t);
  hdl_->on_hdl_pose(t, status, fitness, std_xy, std_yaw_deg);
  lt_->on_mcl_status(t, hdl_->mcl_status(), hdl_->match_ratio());
  lt_->on_pose(t, hdl_->std_xy(), hdl_->std_xy(), hdl_->std_yaw_rad());
}

void TrustNodeCore::onMapOdom(double t, const Pose2& mo) {
  advance(t);
  Pose2 ob{0, 0, 0};   // the robot's odom pose at this stamp (nearest within 0.1 s)
  double best = 0.1;
  for (const auto& o : odom_)
    if (std::abs(o.first - t) < best) { best = std::abs(o.first - t); ob = o.second; }
  lt_->on_map_odom(t, mo.x, mo.y, mo.yaw, ob);
}

std::optional<TrustStatus> TrustNodeCore::poll(double min_period_s) {
  if (!now_) return std::nullopt;
  if (last_poll_t_ && *now_ - *last_poll_t_ < min_period_s - 1e-9 && *now_ >= *last_poll_t_) return std::nullopt;
  last_poll_t_ = *now_;
  const auto ls = lio_->status(*now_);
  lt_->on_lio_health(*now_, ls.first);
  const auto s = lt_->status(*now_);
  return TrustStatus{*now_, s.first, s.second, ls.first, ls.second};
}

}  // namespace loc_trust_dora
