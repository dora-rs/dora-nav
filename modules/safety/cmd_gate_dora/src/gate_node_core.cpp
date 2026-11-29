#include "gate_node_core.h"

#include <sstream>

namespace cmd_gate_dora {

GateNodeCore::GateNodeCore(GateParams p, double chassis_arm_grace_s) : logic_(p), chassis_arm_grace_s_(chassis_arm_grace_s) {}

void GateNodeCore::disarm(const std::string& why) {
  if (armed_) pending_cancel_ = why;
  armed_ = false;
}

void GateNodeCore::on_chassis(double t, bool armed, const std::string& reason) {
  if (armed_ && !armed && t - armed_since_ > chassis_arm_grace_s_ + 1e-9) disarm("chassis:" + reason);
}

void GateNodeCore::on_cmd(double t, double vx, double vy, double wz) { logic_.on_cmd(t, vx, vy, wz); }

void GateNodeCore::on_cancel_request(double) {
  if (armed_ && pending_cancel_.empty()) pending_cancel_ = "user";  // a disarm / e-stop in the same tick wins
}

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
  std::string why = pending_cancel_;
  if (!why.empty()) {
    repeat_reason_ = why; repeat_at_ = t + cancel_repeat_s;
  } else if (!repeat_reason_.empty() && (armed_ || t >= repeat_at_ - 1e-9)) {
    if (!armed_) why = repeat_reason_;  // still disarmed: repeat once; re-armed meanwhile: drop it
    repeat_reason_.clear();
  }
  k.cancel = loc_lost || !why.empty();
  k.cancel_reason = !why.empty() ? why : (loc_lost ? "loc_lost" : "");
  pending_cancel_.clear();
  auto out = logic_.output(t);
  if (estop_) { k.reason = "estop"; return k; }
  if (!armed_) { k.reason = "disarmed"; return k; }
  k.cmd = out.first; k.reason = out.second;
  return k;
}

std::string startupLine(const std::string& cfg, const GateParams& p) {
  std::ostringstream o;
  o << "[cmd_gate_dora] " << cfg << ": stale_cmd " << p.stale_cmd_s << " s, stale_status "
    << p.stale_status_s << " s, cancel_after " << p.cancel_after_s << " s, max_vx "
    << (p.max_vx ? std::to_string(*p.max_vx) : "off");
  if (p.min_vx) o << ", min_vx " << std::to_string(*p.min_vx);  // only when set: a robot without it logs as before
  o << ", max_wz " << (p.max_wz ? std::to_string(*p.max_wz) : "off");
  if (p.max_vy > 0) o << ", max_vy " << std::to_string(p.max_vy);  // only when set: vy forced to 0 logs as before
  o << "; starts DISARMED";
  return o.str();
}

}  // namespace cmd_gate_dora
