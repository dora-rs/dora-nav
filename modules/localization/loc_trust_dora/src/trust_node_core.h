// TrustNodeCore: the loc_trust_dora node's logic without dora (Plan 7 M3, final review I2 / I4).
//   - data clock = the newest stamp seen on ANY input; the status is re-judged at it (poll), so a stopped odometry is
//     reported (LioHealth "stale") while hdl / clouds keep arriving -- not only when odometry arrives
//   - an odometry stamp going back or a gap > 0.5 s (bag loop, sensor clock reset, Super-LIO restart in a new odom
//     frame) resets LocTrust / LioHealth / HdlSignals: trust then waits for a new initial pose (loc_refine_dora resets
//     on the same rule and relocalizes)
//   If every input stops, nothing is published: the consumer (cmd_gate, Plan 7 M4) must time the status out itself.
#ifndef LOC_TRUST_DORA_TRUST_NODE_CORE_H_
#define LOC_TRUST_DORA_TRUST_NODE_CORE_H_

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <dora_nav/source_inputs.hpp>
#include <dora_nav/odom_session.hpp>

#include "hdl_signals.h"
#include "lio_health.h"
#include "loc_trust.h"

namespace loc_trust_dora {

struct TrustStatus {
  double t;
  int status;
  std::string reason;
  int lio_status;
  std::string lio_reason;
};

class TrustNodeCore {
 public:
  TrustNodeCore(TrustParams tp, LioParams lp, HdlSignalParams hp);
  void onInitialPose(double t, std::optional<std::string> session={}, bool manual=false);
  void onOdom(double t, const Pose2& odom_base,std::optional<dora_nav::source::Basis> basis={},
              std::optional<std::string> session={});
  void onCloud(double t,std::optional<dora_nav::source::Basis> basis={});
  void onMapPose(double t, const std::string& status, std::optional<double> fitness, double std_xy, double std_yaw_deg,std::optional<dora_nav::source::Basis> basis={});
  void onMapOdom(double t,const Pose2& map_odom,std::optional<dora_nav::source::Basis> basis={},
                 std::optional<std::string> session={});
  const std::optional<std::string>& odomSession() const { return odom_session_.value(); }
  void configureSource(dora_nav::source::SourceContext context);
  void onExecutionReset(const dora_nav::source::ResetRef&);
  void onTick(uint64_t now_ns);
  void invalidateSource(const std::string& slot);
  void rejectSourcePacket(const std::string& slot,std::string_view packet);
  dora_nav::source::Basis executionStatus(uint64_t now_ns,const dora_nav::source::SourcePolicy& policy);
  // the status at the data clock, at most one per min_period_s of data time (nullopt: nothing new / no data yet)
  std::optional<TrustStatus> poll(double min_period_s = 0.05);
  size_t restarts() const { return restarts_; }

  static constexpr double kRestartGapS = 0.5;   // as pose_fuser and loc_refine_dora

 private:
  dora_nav::OdomSession odom_session_;
  // A one-shot automatic initial pose can overtake its odometry on a different
  // Dora input. It cannot establish the origin; hold at most one until it matches.
  struct PendingInitialPose { double t; std::string session; };
  std::optional<PendingInitialPose> pending_initial_pose_;
  void advance(double t);
  void reset();
  // Source mode: Dora does not order different inputs, so the transform pose_fuser built
  // from odom N can reach loc_trust before odom N (Orin P4A shakedown 3). A transform with no
  // buffered odom within kMatchWindowS, whose odom can still arrive, is held until the odom
  // stream reaches its stamp or the data clock passes the window; it is then matched exactly
  // as an in-order transform. Until then the previous transform and its odom stand.
  static constexpr double kMatchWindowS = 0.1;
  void applyMapOdom(double t,const Pose2& map_odom,std::optional<dora_nav::source::Basis> basis);
  void settleHeldTransform(std::optional<double> odom_t,double data_t);
  void resetHdlWindow();

  bool observe(const std::string&,std::optional<dora_nav::source::Basis>,const std::string&,bool geometry_ok=true,bool require_reset=false);
  std::optional<dora_nav::source::SourceContext> source_;
  std::unique_ptr<dora_nav::source::SourceInputs> inputs_;
  std::optional<dora_nav::source::ResetRef> reset_ref_;
  std::optional<uint64_t> tick_ns_;
  std::optional<uint64_t> odom_generation_,correction_generation_,correction_seq_;
  uint64_t generation_=0,sequence_=0;
  std::optional<dora_nav::source::Basis> last_execution_;
  TrustParams tp_; LioParams lp_; HdlSignalParams hp_;
  std::unique_ptr<LocTrust> lt_;
  std::unique_ptr<LioHealth> lio_;
  std::unique_ptr<HdlSignals> hdl_;
  struct ObservedOdom {double first;Pose2 second;std::optional<dora_nav::source::Basis> basis;};
  std::optional<dora_nav::source::Basis> matched_odom_basis_;
  std::deque<ObservedOdom> odom_;   // last ~2 s, to pair map->odom with the robot's odom pose
  struct HeldTransform {double t;Pose2 map_odom;std::optional<dora_nav::source::Basis> basis;};
  std::optional<HeldTransform> held_transform_;
  std::optional<double> now_, last_odom_t_, last_poll_t_;
  size_t restarts_ = 0;
};

}  // namespace loc_trust_dora

#endif  // LOC_TRUST_DORA_TRUST_NODE_CORE_H_
