// @DRIVER@_core -- the chassis contract logic of the @DRIVER@ adapter (Dora Nav docs/CHASSIS_CONTRACT.md), scaffolded
// by Dora Nav tools/conformance/new_kit.py. Complete as scaffolded: it never touches the hardware; the link
// (src/@DRIVER@_link.cpp) fills BaseStatus from what the base reports and sends the Outs this core asks for.
//
//  disarmed  boots so (reason "boot"); sends nothing
//  arm       refused (reason arm_refused:<why>) when stopping, e-stopped, no base report within base_silent_s
//            (no_base_state), remote control has the base (rc_mode), a fault (base_fault), battery below
//            min_battery_v (low_battery; only when the base reports a battery and min_battery_v > 0); else one
//            mode(command) -> armed
//  armed     every tick one motion: the latest cmd_vel converted (@KINEMATICS@: @CONVERSION@) if it is at most
//            cmd_timeout_s old and the base reported within link_fresh_s; else zero
//  stopping  on disarm, estop, rc_override, base_fault, base_silent (> base_silent_s), upstream_lost (InputClosed /
//            NodeFailed), shutdown (Stop, SIGTERM, SIGINT): zero motion (enable false) for stop_hold_s, then one
//            mode(standby), then silence. After a base_silent stop one more standby when the base speaks again in
//            command mode. Re-arming is always an explicit arm.
//  state     on every change and at least every 0.2 s: {"mode","armed","estop","reason","control_mode","error_code"
//            [,"battery_v"][,"rc"]} (the node adds "timestamp")
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "dora_nav/chassis_contract.hpp"

namespace @NS@ {

constexpr bool kAckermann = @ACKERMANN@;   // the robot's kinematics.type is @KINEMATICS@

// The node's JSON config (gen/chassis.json: config/@DRIVER@_default.json <- chassis.params <- the profile's kinematics).
struct Params {
  std::string port;                 // the hardware link (chassis.params.port)
  double cmd_timeout_s = 0.5;       // <= 0.5 (contract rule 2)
  double stop_hold_s = 0.5;         // zeros this long after a stop, then standby
  double base_silent_s = 1.0;       // no base report this long: base_silent (<= 1.0, contract rule 3)
  double link_fresh_s = 0.15;       // armed: zero motion unless the base reported this recently
  double min_battery_v = 0.0;       // 0: no battery check
  double max_v = 0.0;               // kinematics.max_linear
  double max_reverse = 0.0;         // kinematics.max_reverse (Ackermann); 0: never backwards
  double max_w = 0.0;               // kinematics.max_angular (differential)
  double wheelbase = 0.0;           // kinematics.wheelbase (Ackermann)
  double max_steering_angle = 0.0;  // kinematics.max_steering_angle (Ackermann), the centre angle
};
// The config from JSON; std::runtime_error naming the field when a value is missing or out of range.
Params paramsFromJson(const nlohmann::json& j);

// What the base reported. The link writes it in poll(): heard_t on every frame from the base, the rest as decoded.
struct BaseStatus {
  std::optional<double> heard_t;    // time (the node's monotonic clock) of the last frame from the base
  int control_mode = -1;            // the base's own mode code, -1 until reported (only passed on in state)
  std::optional<bool> rc;           // remote control has taken over; nullopt: the base does not tell (or not yet)
  bool command_mode = false;        // the base is in the mode that takes motion commands
  int fault = 0;                    // 0 = no fault
  std::optional<double> battery_v;  // nullopt: not reported
};

// What the core asks the link to send.
struct Out {
  enum Kind { kMotion, kMode };
  Kind kind = kMotion;
  double v = 0.0;        // motion: m/s
  double x = 0.0;        // motion: Ackermann the steer (rad, centre angle), differential the yaw rate w (rad/s)
  bool enable = false;   // motion: true while armed, false in a stop sequence
  bool command = false;  // mode: true = command mode, false = standby
  static Out motion(double v, double x, bool enable) { return {kMotion, v, x, enable, false}; }
  static Out mode(bool command) { return {kMode, 0.0, 0.0, false, command}; }
};

class Core {
 public:
  explicit Core(Params p) : p_(std::move(p)) {}

  std::vector<Out> onArm(double t, bool arm);
  void onEstop(double t, bool on);
  void onCmdVel(double t, double v, double w);
  void onUpstreamLost(double t) { beginStop(t, "upstream_lost"); }
  bool onStop(double t);   // Stop / signal / end of stream; true: tick the stop sequence to its end
  // One tick: the Outs to send now; *state is set when a state message is due (without "timestamp").
  std::vector<Out> tick(double t, std::optional<nlohmann::json>* state);
  // Last resort when no tick is left and the stop sequence has not ended: zeros + standby at once.
  std::vector<Out> finalOuts(double t);
  // The motion for a command (contract conversion and caps).
  Out convert(double v, double w) const;

  BaseStatus& base() { return base_; }
  const Params& params() const { return p_; }
  const std::string& mode() const { return mode_; }
  const std::string& reason() const { return reason_; }
  bool estop() const { return estop_; }

 private:
  std::vector<Out> refuse(const std::string& why) { reason_ = "arm_refused:" + why; return {}; }
  void beginStop(double t, const std::string& why);
  nlohmann::json stateJson() const;

  Params p_;
  BaseStatus base_;
  std::string mode_ = "disarmed", reason_ = "boot";
  bool estop_ = false, standby_pending_ = false;
  double armed_since_ = 0.0, stop_since_ = 0.0;
  std::optional<double> cmd_t_;
  double cmd_v_ = 0.0, cmd_w_ = 0.0;
  dora_nav::chassis::StateThrottle throttle_;
};

}  // namespace @NS@
