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

std::optional<uint64_t> odomGeneration(const std::string& odom_json) {
  try {
    return dora_nav::source::parse_basis(dora_nav::source::parse_json_strict(odom_json).at("basis")).generation;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

void LocRefineDriver::resetForRestart() {
  odom_.clear();
  acc_.clear();
  clearPendingClouds();
  trust_.reset();
  map_pose_.reset();
  t_first_scan_.reset();
  fsm_ = RelocFsm(cfg_.fsm);
  if (solving_) discard_result_ = true;   // its solve id may collide with the new FSM's
  ++restarts_;
}

bool LocRefineDriver::onOdom(double t, const Eigen::Isometry3d& odom_base, std::optional<uint64_t> generation,
                             std::optional<std::string> session) {
  const auto decision=generation?dora_nav::OdomSession::Decision::accepted:odom_session_.observe(session);
  if(decision==dora_nav::OdomSession::Decision::rejected)return false;
  // a new source generation is a Super-LIO restart even without a gap: loc_trust resets on it and waits for an
  // initial pose, which only the boot path publishes (P4B shakedown 4 pause_hdl)
  const bool restarted = decision==dora_nav::OdomSession::Decision::changed || (generation && generation_ && *generation != *generation_);
  if (restarted || (last_t_ && (t < *last_t_ || t - *last_t_ > kRestartGapS))) resetForRestart();
  if (generation) generation_ = generation;
  last_t_ = t;
  odom_.emplace_back(t, odom_base);
  while (odom_.size() > 2 && odom_.front().first < t - 2.0) odom_.pop_front();
  drainPendingClouds(t, odom_base);
  return true;
}

void LocRefineDriver::clearPendingClouds() {
  dropped_clouds_ += pending_clouds_.size();
  pending_clouds_.clear();
  pending_cloud_storage_ = 0;
}

void LocRefineDriver::drainPendingClouds(double t, const Eigen::Isometry3d& odom_base) {
  for (auto it = pending_clouds_.begin(); it != pending_clouds_.end();) {
    const bool matched = std::abs(it->t - t) < kCloudStampToleranceS;
    if (!matched && it->t >= t - kCloudStampToleranceS) { ++it; continue; }
    if (matched) acc_.add(it->t, odom_base, it->points);
    else ++dropped_clouds_;   // the ordered odom stream has passed this missing stamp
    pending_cloud_storage_ -= it->points.capacity();
    it = pending_clouds_.erase(it);
  }
}

void LocRefineDriver::onCloudBody(double t, const std::vector<Eigen::Vector3f>& pts) {
  if (!std::isfinite(t)) { ++dropped_clouds_; return; }
  if (!t_first_scan_) t_first_scan_ = t;
  const Eigen::Isometry3d* T = nullptr;   // cloud_body carries the odometry's stamp exactly
  for (auto it = odom_.rbegin(); it != odom_.rend(); ++it)
    if (std::abs(it->first - t) < kCloudStampToleranceS) { T = &it->second; break; }
  if (!T && last_t_ && t < *last_t_ - kCloudStampToleranceS) { ++dropped_clouds_; return; }
  std::vector<Eigen::Vector3f> kept;
  kept.reserve(T ? pts.size() : std::min(pts.size(), kMaxPendingCloudPoints));
  for (const auto& p : pts)
    if (p.allFinite() && p.head<2>().norm() >= cfg_.min_range) {
      if (!T && kept.size() == kMaxPendingCloudPoints) { ++dropped_clouds_; return; }
      kept.push_back(p);
    }
  if (T) { acc_.add(t, *T, kept); return; }
  if (kept.capacity() > kMaxPendingCloudPoints) { ++dropped_clouds_; return; }
  while (!pending_clouds_.empty() &&
         (pending_clouds_.size() >= kMaxPendingClouds || pending_cloud_storage_ > kMaxPendingCloudPoints - kept.capacity())) {
    pending_cloud_storage_ -= pending_clouds_.front().points.capacity();
    pending_clouds_.pop_front();
    ++dropped_clouds_;
  }
  pending_cloud_storage_ += kept.capacity();
  pending_clouds_.push_back({t, std::move(kept)});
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
  if (resultReady() && discard_result_) { takeResult(); discard_result_ = false; }   // from before a restart
  if (resultReady()) {
    RelocResult r = takeResult();
    raw_ = {r.x, r.y, r.yaw};
    if (r.accepted) {   // the solve took r.ms: carry the scan-time pose to now with the odometry since the scan
      if (odom_.empty()) {
        r.accepted = false; r.reason = "no_odom_now";
      } else if (t - odom_.back().first > cfg_.max_scan_age_s) {
        r.accepted = false; r.reason = "stale_odom";
      } else if (!plausible_motion(scan_odom_, odom_.back().second, cfg_.max_carry_m, 90.0)) {
        r.accepted = false; r.reason = "implausible_odom";
      } else {
        const Eigen::Isometry3d T = carry_forward(pose2d(r.x, r.y, r.yaw), scan_odom_, odom_.back().second);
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
