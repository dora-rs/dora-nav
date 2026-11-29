// GateNodeCore -- what only the Dora gate node adds around GateLogic (Plan 7 design §4.5): the gate starts disarmed and
// outputs zero until an explicit arm; the e-stop also disarms (after its release the gate stays "disarmed" until armed
// again, and an arm while the e-stop is held is ignored); the goal cancel is a message (no service to wait for). tick()
// runs on the node's timer, so a status that stops arriving still times out (M3 final review I4).
// Plan 7 M5b: every armed -> disarmed transition (disarm, e-stop, or the chassis reporting not armed once
// chassis_arm_grace_s has passed since arming) cancels the goal once on the next tick, with its reason ("disarm",
// "estop", "chassis:<chassis reason>"); a loc_lost cancel in the same tick is merged into it. While still disarmed the
// cancel is repeated once cancel_repeat_s (0.2 s) later: a goal_resume resend already in flight when the first one
// went out would otherwise become ACTIVE behind it and drive on after a re-arm (M5b final review I1).
// Navigation interface v1 (docs/NAV_API.md, 2026-11-29): a user's cancel request while armed cancels the goal once
// (reason "user") through the same cancel output; the gate stays armed. While disarmed there is no goal to cancel.
#pragma once

#include <string>

#include "gate_logic.h"

namespace cmd_gate_dora {

class GateNodeCore {
 public:
  explicit GateNodeCore(GateParams p = {}, double chassis_arm_grace_s = 0.5);
  void on_cmd(double t, double vx, double wz) { on_cmd(t, vx, 0.0, wz); }
  void on_cmd(double t, double vx, double vy, double wz);   // vy capped by GateParams::max_vy (default 0: forced to 0)
  void on_status(double t, int code);
  void on_estop(double t, bool on);
  void on_arm(double t, bool arm);
  void on_chassis(double t, bool armed, const std::string& reason);
  void on_cancel_request(double t);
  struct Tick { Twist cmd; std::string reason, cancel_reason; bool armed = false, estop = false, cancel = false; };
  Tick tick(double t);

 private:
  void disarm(const std::string& why);
  GateLogic logic_;
  double chassis_arm_grace_s_, armed_since_ = 0;
  bool armed_ = false, estop_ = false;
  std::string pending_cancel_;  // reason of a disarm not yet announced; empty: none
  std::string repeat_reason_;   // the announced disarm's reason, repeated once at repeat_at_ while still disarmed
  double repeat_at_ = 0;
  static constexpr double cancel_repeat_s = 0.2;
};

// The node's start-up line (stdout): the config file and the parameters in force (min_vx only when set).
std::string startupLine(const std::string& cfg, const GateParams& p);

}  // namespace cmd_gate_dora
