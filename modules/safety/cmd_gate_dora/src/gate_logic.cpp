// GateLogic -- superlio_nav/gate.py ported line by line (see gate_logic.h).
#include "gate_logic.h"

#include <algorithm>

namespace cmd_gate_dora {

GateLogic::GateLogic(GateParams p) : p_(p) {}

void GateLogic::on_cmd(double t, double vx, double vy, double wz) { cmd_ = std::make_pair(t, Twist{vx, vy, wz}); }

void GateLogic::on_status(double t, int code) { status_ = std::make_pair(t, code); }

void GateLogic::on_estop(bool on) { estop_ = on; }

const char* GateLogic::loc_reason(double t) const {
  if (!status_) return "no_status";
  if (t - status_->first > p_.stale_status_s) return "stale_status";
  if (status_->second != NORMAL) return "not_localized";
  return nullptr;
}

std::pair<Twist, std::string> GateLogic::output(double t, bool apply_velocity_caps) const {
  const Twist zero{};
  if (estop_) return {zero, "estop"};
  if (const char* r = loc_reason(t)) return {zero, r};
  if (!cmd_) return {zero, "no_cmd"};
  if (t - cmd_->first > p_.stale_cmd_s) return {zero, "stale_cmd"};
  Twist v = cmd_->second;
  if (!apply_velocity_caps) return {v, "ok"};
  if (p_.max_vx) v.vx = std::min(std::max(v.vx, p_.min_vx.value_or(0.0)), *p_.max_vx);
  v.vy = std::min(std::max(v.vy, -p_.max_vy), p_.max_vy);
  if (p_.max_wz) v.wz = std::min(std::max(v.wz, -*p_.max_wz), *p_.max_wz);
  return {v, "ok"};
}

bool GateLogic::take_loc_lost_edge(double t) {
  const bool ok = loc_reason(t) == nullptr;
  const bool edge = was_ok_ && !ok;
  was_ok_ = ok;
  return edge;
}

bool GateLogic::take_cancel_request(double t, bool service_ready) {
  const bool ok = loc_reason(t) == nullptr;
  if (ok) {
    lost_since_.reset(); cancel_sent_ = false;
  } else if (cancel_was_ok_) {
    lost_since_ = t; cancel_sent_ = false;
  }
  cancel_was_ok_ = ok;
  if (ok || !lost_since_ || cancel_sent_) return false;
  if (t - *lost_since_ + 1e-9 >= p_.cancel_after_s && service_ready) {
    cancel_sent_ = true;
    return true;
  }
  return false;
}

}  // namespace cmd_gate_dora
