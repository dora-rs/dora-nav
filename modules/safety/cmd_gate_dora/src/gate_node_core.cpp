#include "gate_node_core.h"

namespace cmd_gate_dora {

GateNodeCore::GateNodeCore(GateParams p, double chassis_arm_grace_s) : logic_(p), chassis_arm_grace_s_(chassis_arm_grace_s) {}

void GateNodeCore::disarm(const std::string& why) {
  if (armed_) pending_cancel_ = why;
  armed_ = false;
}

void GateNodeCore::on_chassis(double t, bool armed, const std::string& reason) {
  if (armed_ && !armed && t - armed_since_ > chassis_arm_grace_s_ + 1e-9) disarm("chassis:" + reason);
}

void GateNodeCore::on_cmd(double t, double vx, double wz) { logic_.on_cmd(t, vx, 0.0, wz); }

void GateNodeCore::on_status(double t, int code) { logic_.on_status(t, code); }

void GateNodeCore::on_estop(double, bool on) {
  estop_ = on;
  logic_.on_estop(on);
  if (on) disarm("estop");  // the e-stop also disarms: releasing it does not re-arm
}

void GateNodeCore::on_arm(double t, bool arm) {
  if (arm && estop_) return;  // no arming while the e-stop is held
  if (!arm) { disarm("disarm"); return; }
  if (!armed_) armed_since_ = t;
  armed_ = true;
}

GateNodeCore::Tick GateNodeCore::tick(double t) {
  Tick k;
  k.armed = armed_; k.estop = estop_;
  const bool loc_lost = logic_.take_cancel_request(t, true);  // a message in Dora: always "ready"
  k.cancel = loc_lost || !pending_cancel_.empty();
  k.cancel_reason = !pending_cancel_.empty() ? pending_cancel_ : (loc_lost ? "loc_lost" : "");
  pending_cancel_.clear();
  auto out = logic_.output(t);
  if (estop_) { k.reason = "estop"; return k; }
  if (!armed_) { k.reason = "disarmed"; return k; }
  k.cmd = out.first; k.reason = out.second;
  return k;
}

}  // namespace cmd_gate_dora
