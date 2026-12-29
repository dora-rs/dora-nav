// pose_fuser: map->odom from map-localization poses (map->base_footprint at a scan time) and the odometry
// (odom->base_footprint) at the same instant; map->base_footprint = map->odom * odom->base_footprint at the odometry
// rate. No TF tree: Plan 7 design §4.1 passes frames explicitly in messages.
#ifndef POSE_FUSER_POSE_FUSER_H_
#define POSE_FUSER_POSE_FUSER_H_

#include <cstddef>
#include <deque>
#include <optional>
#include <utility>
#include <memory>
#include <dora_nav/source_inputs.hpp>
#include <dora_nav/odom_session.hpp>

#include <Eigen/Geometry>

namespace pose_fuser {

struct FuserOutput {
  std::optional<Eigen::Isometry3d> map_odom;   // set when map->odom was (re)computed
  std::optional<Eigen::Isometry3d> map_base;   // set for an odometry sample once map->odom is known
  std::optional<dora_nav::source::Basis> map_odom_basis,map_base_basis;
  bool reset = false;                          // odometry clock jumped back or restarted: history and map->odom cleared
};

class PoseFuser {
 public:
  // history_s: odometry kept for matching late map poses; max_gap_s: largest odometry gap that is interpolated;
  // An optional legacy odom_session change also resets the origin, including a restart with no timestamp gap.
  // restart_gap_s remains the compatibility fallback for producers without a session identity.
  explicit PoseFuser(double history_s = 2.0, double max_gap_s = 0.2,
                     double restart_gap_s = dora_nav::OdomSession::kRestartGapS);

  FuserOutput onOdom(double t,const Eigen::Isometry3d& odom_base,std::optional<dora_nav::source::Basis> basis={}, std::optional<std::string> session={});
  FuserOutput onMapPose(double t,const Eigen::Isometry3d& map_base,std::optional<dora_nav::source::Basis> basis={},const std::string& status="CORRECTED");
  void validateOutput(FuserOutput&,uint64_t now_ns) const;
  void configureSource(dora_nav::source::SourceContext context);
  bool onExecutionReset(const dora_nav::source::ResetRef&);
  dora_nav::source::Basis rejectSourcePacket(const std::string& slot,std::string_view packet);
  dora_nav::source::Basis invalidateSource(const std::string& reason);
  void reset();
  const std::optional<std::string>& odomSession() const { return odom_session_.value(); }

  size_t dropped() const { return dropped_; }   // map poses that could not be matched to odometry

 private:
  enum class Match { kOk, kNotYet, kNever };
  struct OdomMatch {Eigen::Isometry3d pose;std::optional<dora_nav::source::Basis> before_basis,after_basis;double weight=0;};
  struct StampedPose {double t;Eigen::Isometry3d pose;std::optional<dora_nav::source::Basis> basis;};
  Match odomAt(double t,OdomMatch& out) const;   // interpolated odom->base at t
  void resolvePending(FuserOutput& out);

  dora_nav::OdomSession odom_session_;
  double history_s_, max_gap_s_, restart_gap_s_;
  std::deque<StampedPose> odom_;      // ascending stamps
  std::deque<StampedPose> pending_;   // map poses newer than the newest odometry
  std::optional<Eigen::Isometry3d> map_odom_;
  void applyCorrection(const StampedPose&,const OdomMatch&,FuserOutput&);
  std::optional<dora_nav::source::SourceContext> source_;
  std::unique_ptr<dora_nav::source::SourceInputs> inputs_;
  std::optional<dora_nav::source::ResetRef> reset_ref_;
  std::optional<dora_nav::source::Basis> transform_basis_;
  std::optional<uint64_t> odom_generation_,correction_generation_;
  uint64_t generation_=0,pose_seq_=0,transform_seq_=0;
  size_t dropped_ = 0;
  static constexpr size_t kMaxPending = 10;
};

}  // namespace pose_fuser

#endif  // POSE_FUSER_POSE_FUSER_H_
