#include "driver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

#include <dora_nav/source_basis.hpp>

#include "superlio_loc_refine/pose_util.hpp"

namespace loc_refine_dora {
using namespace superlio_loc_refine;

LocRefineDriver::LocRefineDriver(DriverConfig cfg, SolveFn solve, bool async)
    : cfg_(std::move(cfg)), solve_(std::move(solve)), async_(async), fsm_(cfg_.fsm), acc_(cfg_.window_s, 0.05f) {}

std::optional<uint64_t> LocRefineDriver::cloudBodyChecksum(double t, std::string_view xyzi) const {
  // An in-order untagged packet is paired by timestamp alone. A cloud
  // ahead of its odometry can still belong to the first tagged session.
  if (!odom_session_.value() && last_t_ && std::abs(*last_t_ - t) < kCloudStampToleranceS) return {};
  uint64_t hash = 0xcbf29ce484222325ULL;
  for (unsigned char byte : xyzi) hash = (hash ^ byte) * 0x100000001b3ULL;
  return hash;
}

std::optional<uint64_t> odomGeneration(const std::string& odom_json) {
  try {
    return dora_nav::source::parse_basis(dora_nav::source::parse_json_strict(odom_json).at("basis")).generation;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

void LocRefineDriver::resetForRestart(bool verify_pending) {
  odom_.clear();
  acc_.clear();
  if (verify_pending) {
    // Independent Dora input queues can deliver several new clouds before
    // their first odom. Keep them quarantined until the new frame identifies them.
    for (auto& cloud : pending_clouds_) cloud.state = PendingState::VerifyAfterRestart;
  } else {
    clearPendingClouds();
  }
  trust_.reset();
  map_pose_.reset();
  t_first_scan_.reset();
  fsm_ = RelocFsm(cfg_.fsm);
  if (solving_) discard_result_ = true;   // its solve id may collide with the new FSM's
  ++restarts_;
}

bool LocRefineDriver::onOdom(double t, const Eigen::Isometry3d& odom_base, std::optional<uint64_t> generation,
                             std::optional<std::string> session, std::optional<uint64_t> cloud_checksum) {
  using Session = dora_nav::OdomSession;
  const auto decision = generation ? Session::Decision::accepted : odom_session_.observe(session);
  if (decision == Session::Decision::rejected) return false;
  // A new source generation also needs a fresh initial pose, even without a time gap.
  const bool tagged = !generation && session;
  const bool restarted = decision == Session::Decision::changed ||
                         (generation && generation_ && *generation != *generation_);
  if (restarted || (last_t_ && Session::timeDiscontinuity(*last_t_, t, tagged)))
    resetForRestart(tagged && cloud_checksum);
  if (generation) generation_ = generation;
  last_t_ = t;
  odom_.push_back({t, odom_base, cloud_checksum});
  while (odom_.size() > 2 && odom_.front().t < t - 2.0) odom_.pop_front();
  drainPendingClouds();
  return true;
}

void LocRefineDriver::clearPendingClouds() {
  dropped_clouds_ += pending_clouds_.size();
  pending_clouds_.clear();
  pending_cloud_storage_ = 0;
}

void LocRefineDriver::drainPendingClouds() {
  auto& [t, odom_base, expected, paired] = odom_.back();
  for (auto it = pending_clouds_.begin(); it != pending_clouds_.end();) {
    // Old odom may still arrive after the first cloud of a replay.
    if (it->state == PendingState::AwaitRestart) { ++it; continue; }
    const bool matched = std::abs(it->t - t) < kCloudStampToleranceS;
    if (!matched && it->t >= t - kCloudStampToleranceS) { ++it; continue; }
    const bool verified = expected ? (!paired && it->checksum == expected)
                                   : it->state == PendingState::AwaitOdom;
    // A cloud ahead of the previous odom can belong to the next session
    // even if the old producer stopped before sending its last cloud.
    const bool early = odom_.size() > 1 && it->t > odom_[odom_.size() - 2].t + kCloudStampToleranceS;
    if (matched && verified) {
      if (!t_first_scan_) t_first_scan_ = it->t;
      acc_.add(it->t, odom_base, it->points);
      paired = true;
    } else if (expected && it->checksum && it->state == PendingState::AwaitOdom && (paired || early)) {
      // Keep it in the bounded queue. Only a new odom with a matching
      // timestamp and checksum can release it after a restart.
      it->state = PendingState::AwaitRestart;
      ++it;
      continue;
    } else {
      ++dropped_clouds_;
    }
    pending_cloud_storage_ -= it->points.capacity();
    it = pending_clouds_.erase(it);
  }
}

void LocRefineDriver::onCloudBody(double t, const std::vector<Eigen::Vector3f>& pts, std::optional<uint64_t> checksum) {
  if (!std::isfinite(t)) { ++dropped_clouds_; return; }
  const Eigen::Isometry3d* T = nullptr;   // cloud_body carries the odometry's stamp exactly
  bool replay = false;
  for (auto it = odom_.rbegin(); it != odom_.rend(); ++it) {
    if (std::abs(it->t - t) >= kCloudStampToleranceS) continue;
    if (it->cloud_checksum && it->paired) { replay = true; break; }
    if (it->cloud_checksum && it->cloud_checksum != checksum) continue;
    T = &it->pose;
    it->paired = true;
    break;
  }
  // A restarted sensor can also roll its clock back. Only a verified packet
  // can safely wait for that restart instead of being rejected as stale.
  const bool older = last_t_ && t < *last_t_ - kCloudStampToleranceS;
  if (!T && older && !(checksum && odom_session_.value())) { ++dropped_clouds_; return; }
  std::vector<Eigen::Vector3f> kept;
  kept.reserve(T ? pts.size() : std::min(pts.size(), kMaxPendingCloudPoints));
  for (const auto& p : pts)
    if (p.allFinite() && p.head<2>().norm() >= cfg_.min_range) {
      if (!T && kept.size() == kMaxPendingCloudPoints) { ++dropped_clouds_; return; }
      kept.push_back(p);
    }
  if (T) {
    if (!t_first_scan_) t_first_scan_ = t;
    acc_.add(t, *T, kept);
    return;
  }
  if (kept.capacity() > kMaxPendingCloudPoints) { ++dropped_clouds_; return; }
  while (!pending_clouds_.empty() &&
         (pending_clouds_.size() >= kMaxPendingClouds || pending_cloud_storage_ > kMaxPendingCloudPoints - kept.capacity())) {
    pending_cloud_storage_ -= pending_clouds_.front().points.capacity();
    pending_clouds_.pop_front();
    ++dropped_clouds_;
  }
  pending_cloud_storage_ += kept.capacity();
  const auto state = older || replay ? PendingState::AwaitRestart : PendingState::AwaitOdom;
  pending_clouds_.push_back({t, std::move(kept), checksum, state});
}

void LocRefineDriver::onTrust(double t, bool ok, std::optional<std::string> session) {
  if(!odom_session_.matches(session))return;
  trust_ = std::make_pair(t, ok);
}

void LocRefineDriver::onMapPose(double t, double x, double y, double yaw) {
  map_pose_ = std::make_pair(t, std::array<double, 3>{x, y, yaw});
}

void LocRefineDriver::onExecutionReset(std::optional<dora_nav::source::ResetRef> ref) {
  if(ref&&reset_ref_&&dora_nav::source::same_reset(*ref,*reset_ref_))return;
  if(solving_)discard_result_=true;
  reset_ref_=std::move(ref);acc_.clear();clearPendingClouds();map_pose_.reset();trust_.reset();
}
void LocRefineDriver::onManualInitialPose(double t) { fsm_.on_manual_initialpose(last_t_ ? *last_t_ : t); }

bool LocRefineDriver::scanFresh(double t) const { return acc_.size() > 0 && t - acc_.latest_t() <= cfg_.max_scan_age_s; }

bool LocRefineDriver::trustOk(double t) const {
  return trust_ && t - trust_->first <= cfg_.trust_stale_s && trust_->second;
}

bool LocRefineDriver::resultReady() {
  if (!solving_) return false;
  if (async_) return future_.valid() && future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  return sync_result_.has_value();
}

RelocResult LocRefineDriver::takeResult() {
  solving_ = false;
  if (async_) return future_.get();
  RelocResult r = *sync_result_;
  sync_result_.reset();
  return r;
}

std::optional<Publish> LocRefineDriver::tick(double t) {
  std::optional<Publish> out;
  // Poll once. An old solve becoming ready between two polls must still be discarded.
  const bool ready = resultReady();
  if (ready && discard_result_) {
    takeResult();
    discard_result_ = false;
  } else if (ready) {
    RelocResult r = takeResult();
    raw_ = {r.x, r.y, r.yaw};
    if (r.accepted) {   // the solve took r.ms: carry the scan-time pose to now with the odometry since the scan
      if (odom_.empty()) {
        r.accepted = false; r.reason = "no_odom_now";
      } else if (t - odom_.back().t > cfg_.max_scan_age_s) {
        r.accepted = false; r.reason = "stale_odom";
      } else if (!plausible_motion(scan_odom_, odom_.back().pose, cfg_.max_carry_m, 90.0)) {
        r.accepted = false; r.reason = "implausible_odom";
      } else {
        const Eigen::Isometry3d T = carry_forward(pose2d(r.x, r.y, r.yaw), scan_odom_, odom_.back().pose);
        r.x = T.translation().x(); r.y = T.translation().y(); r.yaw = yaw_of(T);
      }
    }
    std::optional<std::array<double, 3>> mp;
    if (map_pose_ && t - map_pose_->first < 2.0) mp = map_pose_->second;
    const FsmAction a = fsm_.on_result(t, solve_tag_, r, mp);
    act(a, t, out);   // publish first, so the report carries t_published
    report(r, a, t);
  }
  const bool data_ready = solve_ && scanFresh(t) && acc_.span_s() >= 0.8 * cfg_.window_s &&
                          acc_.num_points() >= cfg_.min_points;
  act(fsm_.tick(t, data_ready, trustOk(t)), t, out);
  return out;
}

void LocRefineDriver::act(const FsmAction& a, double t, std::optional<Publish>& out) {
  if (a.publish) { out = Publish{t, a.x, a.y, a.yaw,solve_reset_ref_,odom_session_.value()}; t_published_ = t; }
  if (!a.start_solve) return;
  if (solving_ || !solve_ || !scanFresh(t)) { fsm_.on_start_refused(t); return; }   // a start we cannot honour
  solve_tag_ = fsm_.current_solve_id();
  solve_reset_ref_=reset_ref_;
  auto scan = acc_.cloud_in_latest_base();
  scan_odom_ = acc_.latest_pose();
  t_scan_ = acc_.latest_t();
  solving_ = true;
  if (async_) future_ = std::async(std::launch::async, [s = solve_, scan = std::move(scan)] { return s(scan); });
  else sync_result_ = solve_(scan);
}

void LocRefineDriver::report(const RelocResult& r, const FsmAction& a, double t) {
  std::ostringstream o;
  o.precision(4);
  o << std::fixed << "{\"solve_id\": " << solve_tag_ << ", \"accepted\": " << (r.accepted ? "true" : "false")
    << ", \"reason\": \"" << r.reason << "\", \"published\": " << (a.publish ? "true" : "false") << ", \"x\": " << r.x
    << ", \"y\": " << r.y << ", \"yaw\": " << r.yaw << ", \"z\": " << r.z << ", \"roll\": " << r.roll
    << ", \"pitch\": " << r.pitch << ", \"inliers\": " << r.inliers << ", \"overlap\": " << r.overlap
    << ", \"second_overlap\": " << r.second_overlap << ", \"ms\": " << r.ms << ", \"x_scan\": " << raw_[0]
    << ", \"y_scan\": " << raw_[1] << ", \"yaw_scan\": " << raw_[2] << ", \"t_scan\": " << t_scan_
    << ", \"t_first_scan\": " << (t_first_scan_ ? *t_first_scan_ : -1.0) << ", \"t_now\": " << t
    << ", \"t_published\": " << (a.publish ? t_published_ : -1.0) << ", \"state\": \"" << to_string(fsm_.state())
    << "\"}";
  results_.push_back(o.str());
}

std::vector<std::string> LocRefineDriver::takeResults() {
  std::vector<std::string> r;
  r.swap(results_);
  return r;
}

}  // namespace loc_refine_dora
