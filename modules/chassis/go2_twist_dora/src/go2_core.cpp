// Go2Core -- see go2_core.h.
#include "go2_core.h"

#include <algorithm>
#include <cmath>

namespace go2_twist {

namespace {
constexpr double kEps = 1e-9;
}

Go2Core::Go2Core(SportLink& link, Go2Params p) : link_(link), p_(std::move(p)) {}

void Go2Core::onCmd(double t, double v, double w) {
  if (!std::isfinite(v) || !std::isfinite(w)) v = w = 0.0;  // a broken command means stop, never NaN on the wire
  cmd_t_ = t; cmd_v_ = v; cmd_w_ = w;
}

bool Go2Core::walkable(const Feedback& fb) const {
  if (fb.sport_t < 0) return false;
  const bool mode_ok = std::find(p_.walk_modes.begin(), p_.walk_modes.end(), fb.mode) != p_.walk_modes.end();
  const bool code_ok = std::find(p_.walk_error_codes.begin(), p_.walk_error_codes.end(),
                                 static_cast<long>(fb.error_code)) != p_.walk_error_codes.end();
  return mode_ok && code_ok;
}

bool Go2Core::rcActive(const Feedback& fb, double t) const {
  if (fb.rc_t < 0 || t - fb.rc_t > p_.rc_hold_s + kEps) return false;  // nobody touched the remote lately
  if (fb.rc_keys != 0) return true;
  for (double s : fb.rc_sticks)
    if (std::fabs(s) > p_.rc_deadzone) return true;
  return false;  // the all-zero frames the remote sends on release
}

void Go2Core::beginStop(double t, const std::string& why) {
  if (mode_ != "armed") return;
  mode_ = "stopping"; reason_ = why; stop_why_ = why; stop_since_ = t; stop_ticks_ = 0;
  if (why == "base_silent") resend_pending_ = true;
}

void Go2Core::onArm(double t, bool arm) {
  if (!arm) { beginStop(t, "disarm"); return; }
  if (mode_ == "armed") return;
  if (mode_ == "stopping") { reason_ = "arm_refused:stopping"; return; }
  if (estop_) { reason_ = "arm_refused:estop"; return; }
  const Feedback fb = link_.feedback();
  if (fb.sport_t < 0 || t - fb.sport_t > p_.link_fresh_s + kEps) { reason_ = "arm_refused:no_feedback"; return; }
  if (rcActive(fb, t)) { reason_ = "arm_refused:rc_active"; return; }
  if (!walkable(fb)) { reason_ = "arm_refused:not_walkable"; return; }
  if (fb.low_t < 0 || t - fb.low_t > p_.base_silent_s + kEps) { reason_ = "arm_refused:no_battery_state"; return; }
  if (fb.soc < p_.min_battery_soc) { reason_ = "arm_refused:low_battery"; return; }
  mode_ = "armed"; reason_ = "armed";
  boot_done_ = true; boot_since_ = -1;          // armed sending takes over from the boot StopMove
  resend_pending_ = false; resend_since_ = -1;
}

void Go2Core::onEstop(double t, bool on) {
  estop_ = on;
  if (!on) return;
  if (mode_ == "armed") beginStop(t, "estop");
  else reason_ = "estop";
}

void Go2Core::onUpstreamLost(double t) { beginStop(t, "upstream_lost"); }

void Go2Core::requestShutdown(double t) { beginStop(t, "shutdown"); }

Go2Core::Tick Go2Core::tick(double t) {
  Tick k;
  const Feedback fb = link_.feedback();
  const double age = fb.sport_t < 0 ? -1.0 : t - fb.sport_t;
  const bool fresh = fb.sport_t >= 0 && age <= p_.link_fresh_s + kEps;
  const bool silent = fb.sport_t < 0 || age > p_.base_silent_s + kEps;
  k.rc_active = rcActive(fb, t);
  k.walkable = walkable(fb);
  if (mode_ == "armed") {
    if (silent) beginStop(t, "base_silent");
    else if (k.rc_active) beginStop(t, "rc_override");
    else if (!k.walkable) beginStop(t, "base_fault");
  }
  if (mode_ == "armed") {
    if (fresh && t - cmd_t_ <= p_.cmd_timeout_s + kEps) {
      k.v = std::clamp(cmd_v_, -p_.max_v, p_.max_v);   // a reverse command stays reverse (or zero), never forward
      k.w = std::clamp(cmd_w_, -p_.max_w, p_.max_w);
      link_.sendMove(k.v, 0.0, k.w);                  // differential use: never a lateral speed
      k.sent = "move";
    } else {                                           // command timeout or stale feedback: stand still, every tick
      link_.sendStopMove();
      k.sent = "stop_move";
    }
  } else if (mode_ == "stopping") {
    const bool more = stop_why_ == "rc_override" ? stop_ticks_ < p_.rc_stop_ticks
                                                 : t - stop_since_ < p_.stop_hold_s - kEps;
    if (more) { link_.sendStopMove(); k.sent = "stop_move"; ++stop_ticks_; }
    else mode_ = "disarmed";
  }
  if (mode_ == "disarmed") {
    // StopMove series while disarmed: each starts only with fresh reports and the remote idle, each skips the ticks
    // when someone operates the remote
    if (resend_pending_ && fresh && !k.rc_active) { resend_pending_ = false; resend_since_ = t; }
    if (!boot_done_ && fresh && k.walkable && !k.rc_active) { boot_done_ = true; boot_since_ = t; }
    bool want = false;
    for (double* since : {&resend_since_, &boot_since_}) {
      if (*since < 0) continue;
      if (t - *since < p_.stop_hold_s - kEps) want = true;
      else *since = -1;
    }
    if (want && !k.rc_active) { link_.sendStopMove(); k.sent = "stop_move"; }
  }
  k.armed = mode_ == "armed"; k.estop = estop_; k.mode = mode_; k.reason = reason_;
  k.fb = fb; k.fresh = fresh; k.feedback_age_s = age;
  return k;
}

void Go2Core::shutdown(double t) {
  (void)t;
  if (mode_ == "disarmed") return;
  for (int i = 0; i < 3; ++i) link_.sendStopMove();
  mode_ = "disarmed"; reason_ = "shutdown";
}

}  // namespace go2_twist
