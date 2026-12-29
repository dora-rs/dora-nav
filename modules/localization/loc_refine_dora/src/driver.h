// LocRefineDriver: superlio_loc_refine's ROS node logic without ROS (Plan 7 M3). Scans come as cloud_body (already
// undistorted, in base_footprint, stamped like the odometry), odometry as odom->base_footprint; every time is a data
// stamp (the node ticks it on each odometry message), so replays are reproducible.
//   accumulate window_s of scans -> data_ready -> RelocFsm -> solve (async in the node, sync in tests) -> carry the
//   scan-time result to "now" with the odometry (reject stale / implausible odometry) -> publish unless it agrees with
//   a recent map pose -> one JSON result line per solve (the ROS loc_refine/result keys).
#ifndef LOC_REFINE_DORA_DRIVER_H_
#define LOC_REFINE_DORA_DRIVER_H_

#include <array>
#include <deque>
#include <functional>
#include <future>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <dora_nav/reset_ref.hpp>
#include <dora_nav/odom_session.hpp>

#include <Eigen/Geometry>

#include "driver_config.h"
#include "superlio_loc_refine/reloc_fsm.hpp"
#include "superlio_loc_refine/reloc_solver.hpp"
#include "superlio_loc_refine/scan_accumulator.hpp"

namespace loc_refine_dora {

// The basis generation of a source-mode odometry message; nullopt when it has no parsable basis (legacy odom).
std::optional<uint64_t> odomGeneration(const std::string& odom_json);

struct Publish { double t, x, y, yaw; std::optional<dora_nav::source::ResetRef> base_reset_ref; std::optional<std::string> odom_session; };   // initial pose to send (base_footprint in the map)

class LocRefineDriver {
 public:
  using SolveFn = std::function<superlio_loc_refine::RelocResult(const std::vector<Eigen::Vector3f>&)>;
  // solve may be empty until the map is loaded (setSolveFn); async = run each solve on std::async
  LocRefineDriver(DriverConfig cfg, SolveFn solve, bool async);
  void setSolveFn(SolveFn solve) { solve_ = std::move(solve); }

  // generation: the odometry source's basis generation (source mode); a change is a Super-LIO restart, like a gap
  bool onOdom(double t, const Eigen::Isometry3d& odom_base, std::optional<uint64_t> generation = std::nullopt,
              std::optional<std::string> session = {}, std::optional<uint64_t> cloud_checksum = {});
  // FNV-1a over the original XYZI/v1 bytes when a session may need verification.
  std::optional<uint64_t> cloudBodyChecksum(double t, std::string_view xyzi) const;
  void onCloudBody(double t, const std::vector<Eigen::Vector3f>& pts_in_base,
                   std::optional<uint64_t> checksum = {});   // future stamps wait for matching odom
  void onTrust(double t, bool ok, std::optional<std::string> session = {});
  const std::optional<std::string>& odomSession() const { return odom_session_.value(); }
  void onMapPose(double t, double x, double y, double yaw);
  // t is ignored when odometry has been seen: the FSM runs on the data clock, whatever clock stamped the message
  void onManualInitialPose(double t);
  void onExecutionReset(std::optional<dora_nav::source::ResetRef> ref);
  std::optional<Publish> tick(double t);   // the last publish of this tick, if any

  superlio_loc_refine::RelocState state() const { return fsm_.state(); }
  std::string reason() const { return fsm_.reason(); }
  std::vector<std::string> takeResults();
  size_t droppedClouds() const { return dropped_clouds_; }
  size_t restarts() const { return restarts_; }

 private:
  bool scanFresh(double t) const;
  bool trustOk(double t) const;
  bool resultReady();
  superlio_loc_refine::RelocResult takeResult();
  void act(const superlio_loc_refine::FsmAction& a, double t, std::optional<Publish>& out);
  void report(const superlio_loc_refine::RelocResult& r, const superlio_loc_refine::FsmAction& a, double t);
  void resetForRestart(bool verify_pending);
  void clearPendingClouds();
  void drainPendingClouds();

  dora_nav::OdomSession odom_session_;
  DriverConfig cfg_;
  SolveFn solve_;
  bool async_;
  superlio_loc_refine::RelocFsm fsm_;
  superlio_loc_refine::ScanAccumulator acc_;
  // Dora can deliver cloud_body before the odometry sent ahead of it. Bound both
  // waiting scans and their combined vector capacity (one million point slots,
  // about 12 MiB), including slots left unused by point filtering.
  static constexpr size_t kMaxPendingClouds = 10, kMaxPendingCloudPoints = 1000000;
  static constexpr double kCloudStampToleranceS = 1e-6;
  enum class PendingState { AwaitOdom, AwaitRestart, VerifyAfterRestart };
  struct PendingCloud {
    double t;
    std::vector<Eigen::Vector3f> points;
    std::optional<uint64_t> checksum;
    PendingState state;
  };
  std::deque<PendingCloud> pending_clouds_;
  size_t pending_cloud_storage_ = 0;   // vector capacity, including filtered-out point slots
  struct OdomSample {
    double t;
    Eigen::Isometry3d pose;
    std::optional<uint64_t> cloud_checksum;
    bool paired = false;
  };
  std::deque<OdomSample> odom_;   // last ~2 s
  std::optional<std::pair<double, bool>> trust_;
  std::optional<std::pair<double, std::array<double, 3>>> map_pose_;
  std::future<superlio_loc_refine::RelocResult> future_;
  std::optional<superlio_loc_refine::RelocResult> sync_result_;
  std::optional<dora_nav::source::ResetRef> reset_ref_,solve_reset_ref_;
  bool solving_ = false;
  uint64_t solve_tag_ = 0;
  Eigen::Isometry3d scan_odom_ = Eigen::Isometry3d::Identity();
  double t_scan_ = -1, t_published_ = -1;
  std::optional<double> t_first_scan_;
  std::array<double, 3> raw_{0, 0, 0};
  std::vector<std::string> results_;
  size_t dropped_clouds_ = 0, restarts_ = 0;
  std::optional<uint64_t> generation_;   // last odometry source generation seen (source mode)
  std::optional<double> last_t_;   // newest odometry stamp (the data clock)
  bool discard_result_ = false;    // a solve started before a restart: drop its result
};

}  // namespace loc_refine_dora

#endif  // LOC_REFINE_DORA_DRIVER_H_
