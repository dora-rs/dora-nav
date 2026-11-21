// LocTrust: one trust status (0 NORMAL / 2 NOT_LOCALIZED + reason) for the map localization -- line-by-line port of
// superlio_stack superlio_nav/loc_trust.py (Plan 5b/5c, final-review fixes, robot-centric jumps 2026-11-07).
// Combines: an initial pose was given, lio_health, input freshness, the matcher status and match ratio, the pose
// spread, jumps of map->odom (judged at the ROBOT, median of median_n samples, wider yaw limit while turning, held
// recover_s) and convergence after an initial pose (steady within settle_m / settle_deg for settle_window_s).
// Times are seconds on one clock. ROS-free.
#ifndef LOC_TRUST_DORA_LOC_TRUST_H_
#define LOC_TRUST_DORA_LOC_TRUST_H_

#include <array>
#include <deque>
#include <optional>
#include <string>
#include <utility>

namespace loc_trust_dora {

constexpr int NORMAL = 0, NOT_LOCALIZED = 2;

struct Pose2 { double x = 0, y = 0, yaw = 0; };

// map->odom from map->base and odom->base (all planar)
Pose2 compose_map_odom(const Pose2& map_base, const Pose2& odom_base);
// how far map->odom mo_b moves the ROBOT (at odom_base in odom) in the map relative to mo_a
double robot_shift(const Pose2& mo_a, const Pose2& mo_b, const Pose2& odom_base);

struct TrustParams {   // names and defaults as LocTrust.__init__
  double max_std_xy = 0.10, max_std_yaw_deg = 5.0, min_match_ratio = 0.8, max_jump_m = 0.15, max_jump_deg = 4.0,
         jump_window_s = 1.0, recover_s = 3.0, stale_s = 1.0, settle_m = 0.05, settle_deg = 1.5,
         settle_window_s = 2.0;
  int median_n = 5;
  double max_jump_deg_rotating = 7.0, rotating_rate_deg = 5.0;
};

class LocTrust {
 public:
  explicit LocTrust(TrustParams p = {});
  void on_initialpose(double t);
  void on_lio_health(double t, int code);
  void on_mcl_status(double t, int status, double match_ratio);
  void on_pose(double t, double std_x, double std_y, double std_yaw);
  void on_map_odom(double t, double x, double y, double yaw, Pose2 odom_base = {0, 0, 0});
  // not const: after a held jump expires it clears the jump history and starts converging again (as in Python)
  std::pair<int, std::string> status(double t);

 private:
  void start_converging();
  double peak_rate(double t, double oyaw_now) const;

  TrustParams p_;
  double max_std_yaw_, max_jump_rad_, max_jump_rad_rotating_, rotating_rate_, settle_rad_;
  std::deque<std::array<double, 3>> raw_;    // last median_n (x, y, yaw)
  bool converging_ = false;
  std::deque<std::array<double, 4>> settle_;  // (t, x, y, yaw) since steady_since
  std::optional<double> steady_since_, initial_t_, mo_last_t_, jump_t_;
  std::optional<std::array<double, 2>> lio_;   // (t, code)
  std::optional<std::array<double, 3>> mcl_;   // (t, status, match_ratio)
  std::optional<std::array<double, 3>> pose_;  // (t, std_xy, std_yaw)
  std::deque<std::array<double, 4>> mo_;       // (t, x, y, yaw) within jump_window_s
  std::deque<std::array<double, 2>> oyaw_;     // (t, odom yaw of the robot) within jump_window_s
};

}  // namespace loc_trust_dora

#endif  // LOC_TRUST_DORA_LOC_TRUST_H_
