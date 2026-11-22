#include "gate_node_core.h"

namespace cmd_gate_dora {

GateNodeCore::GateNodeCore(GateParams p) : logic_(p) {}

void GateNodeCore::on_cmd(double t, double vx, double wz) { logic_.on_cmd(t, vx, 0.0, wz); }

void GateNodeCore::on_status(double t, int code) { logic_.on_status(t, code); }

void GateNodeCore::on_estop(double, bool on) {
  estop_ = on;
  logic_.on_estop(on);
  if (on) armed_ = false;  // the e-stop also disarms: releasing it does not re-arm
}

void GateNodeCore::on_arm(double, bool arm) {
  if (arm && estop_) return;  // no arming while the e-stop is held
  armed_ = arm;
}

GateNodeCore::Tick GateNodeCore::tick(double t) {
  Tick k;
  k.armed = armed_; k.estop = estop_;
  k.cancel = logic_.take_cancel_request(t, true);  // a message in Dora: always "ready"
  auto out = logic_.output(t);
  if (estop_) { k.reason = "estop"; return k; }
  if (!armed_) { k.reason = "disarmed"; return k; }
  k.cmd = out.first; k.reason = out.second;
  return k;
}

}  // namespace cmd_gate_dora
