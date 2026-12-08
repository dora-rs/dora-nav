// GateLogic -- superlio_nav/gate.py (superlio_stack, Apache-2.0) ported line by line: the ROS-free core of the velocity
// gate. Zero output unless a fresh velocity command AND a fresh NORMAL localization status are present and no e-stop is
// set; never passes a last-known velocity through a gap. Times are seconds on one clock.
// R12: "stop" and "cancel" are separate. output() zeros on stale (> stale_status_s) or non-NORMAL status immediately;
// the goal cancel (take_cancel_request) fires only once localization has been lost CONTINUOUSLY for cancel_after_s.
#pragma once

#include <optional>
#include <string>
#include <utility>

namespace cmd_gate_dora {

constexpr int NORMAL = 0;

struct Twist { double vx = 0, vy = 0, wz = 0; };

struct GateParams {
  double stale_cmd_s = 0.5, stale_status_s = 0.5, cancel_after_s = 2.0;
  std::optional<double> max_vx, max_wz;  // caps (Plan 5a; unset = off): vx clamped to [min_vx or 0, max_vx]
  // Reverse floor (<= 0) from the profile's max_reverse: rendered for Ackermann robots, and for differential ones only
  // when they set max_reverse > 0 (plan 4 wrap-up W6). Unset = no reversing (vx floor 0). Applies only together with
  // max_vx.
  std::optional<double> min_vx;
  // Lateral cap (plan 4 wrap-up W7): vy clamped to [-max_vy, max_vy] whatever the other caps; the default 0 forces vy to
  // 0 (no robot Dora Nav drives today moves sideways, and every planner sends vy 0). Config key max_vy (>= 0).
  double max_vy = 0.0;
};

class GateLogic {
 public:
  explicit GateLogic(GateParams p = {});
  const GateParams& params() const { return p_; }
  void on_cmd(double t, double vx, double vy, double wz);
  void on_status(double t, int code);
  void on_estop(bool on);
  std::pair<Twist, std::string> output(double t, bool apply_velocity_caps = true) const;
  bool take_loc_lost_edge(double t);
  // True exactly when the caller should send the goal cancel now (see gate.py for the episode rules R5 / R12).
  bool take_cancel_request(double t, bool service_ready);

 private:
  const char* loc_reason(double t) const;  // nullptr = localization OK
  GateParams p_;
  std::optional<std::pair<double, Twist>> cmd_;
  std::optional<std::pair<double, int>> status_;
  bool estop_ = false, was_ok_ = false, cancel_was_ok_ = false, cancel_sent_ = false;
  std::optional<double> lost_since_;  // tick time of the OK->lost edge of the current loss episode
};

}  // namespace cmd_gate_dora
