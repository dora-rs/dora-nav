#include "pose_fuser.h"

namespace pose_fuser {

PoseFuser::PoseFuser(double history_s, double max_gap_s, double restart_gap_s)
    : history_s_(history_s), max_gap_s_(max_gap_s), restart_gap_s_(restart_gap_s) {}

void PoseFuser::reset() {
  odom_.clear();
  pending_.clear();
  map_odom_.reset();
}

PoseFuser::Match PoseFuser::odomAt(double t, Eigen::Isometry3d& out) const {
  if (odom_.empty() || t > odom_.back().first) return Match::kNotYet;
  if (t < odom_.front().first) return Match::kNever;
  size_t i = 1;
  while (i < odom_.size() && odom_[i].first < t) ++i;
  if (i == odom_.size() || odom_[i - 1].first == t) { out = odom_[i - 1].second; return Match::kOk; }
  const auto& [ta, A] = odom_[i - 1];
  const auto& [tb, B] = odom_[i];
  if (tb - ta > max_gap_s_) return Match::kNever;
  const double s = (t - ta) / (tb - ta);
  out = Eigen::Isometry3d::Identity();
  out.translation() = (1 - s) * A.translation() + s * B.translation();
  out.linear() = Eigen::Quaterniond(A.linear()).slerp(s, Eigen::Quaterniond(B.linear())).toRotationMatrix();
  return Match::kOk;
}

void PoseFuser::resolvePending(FuserOutput& out) {
  while (!pending_.empty()) {
    Eigen::Isometry3d ob;
    const Match m = odomAt(pending_.front().first, ob);
    if (m == Match::kNotYet) break;
    if (m == Match::kOk) {
      map_odom_ = pending_.front().second * ob.inverse();
      out.map_odom = map_odom_;
    } else {
      ++dropped_;
    }
    pending_.pop_front();
  }
}

FuserOutput PoseFuser::onOdom(double t, const Eigen::Isometry3d& odom_base) {
  FuserOutput out;
  if (!odom_.empty() && (t < odom_.back().first || t - odom_.back().first > restart_gap_s_)) {
    reset();
    out.reset = true;
  }
  if (!odom_.empty() && t == odom_.back().first) odom_.back().second = odom_base;
  else odom_.emplace_back(t, odom_base);
  while (odom_.size() > 2 && odom_.front().first < t - history_s_) odom_.pop_front();
  resolvePending(out);
  if (map_odom_) out.map_base = *map_odom_ * odom_base;
  return out;
}

FuserOutput PoseFuser::onMapPose(double t, const Eigen::Isometry3d& map_base) {
  FuserOutput out;
  Eigen::Isometry3d ob;
  switch (odomAt(t, ob)) {
    case Match::kOk:
      map_odom_ = map_base * ob.inverse();
      out.map_odom = map_odom_;
      break;
    case Match::kNotYet:   // the odometry for this scan has not arrived yet
      pending_.emplace_back(t, map_base);
      if (pending_.size() > kMaxPending) { pending_.pop_front(); ++dropped_; }
      break;
    case Match::kNever:    // older than the odometry history, or inside a gap too long to interpolate
      ++dropped_;
      break;
  }
  return out;
}

}  // namespace pose_fuser
