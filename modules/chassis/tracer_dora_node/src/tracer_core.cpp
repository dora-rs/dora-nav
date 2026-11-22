// TracerCore -- see tracer_core.h.
#include "tracer_core.h"

#include <algorithm>
#include <cmath>

namespace tracer_dora {

TracerCore::TracerCore(CanBus& bus, TracerParams p) : bus_(bus), p_(std::move(p)) {}

void TracerCore::onCmd(double t, double v, double w) { cmd_t_ = t; cmd_v_ = v; cmd_w_ = w; }

void TracerCore::beginStop(double t, const std::string& why) {
  if (mode_ != "armed") return;
  mode_ = "stopping"; reason_ = why; stop_since_ = t;
}

void TracerCore::onArm(double t, bool arm) {
  if (!arm) { beginStop(t, "disarm"); return; }
  if (mode_ == "armed") return;  // never a second 0x421
  if (mode_ == "stopping") { reason_ = "arm_refused:stopping"; return; }
  if (estop_) { reason_ = "arm_refused:estop"; return; }
  const BaseState b = bus_.state();
  if (b.t < 0 || t - b.t > p_.base_silent_s) { reason_ = "arm_refused:no_base_state"; return; }
  if (b.control_mode == 3) { reason_ = "arm_refused:rc_mode"; return; }
  if (b.vehicle_state != 0 || b.error_code != 0) { reason_ = "arm_refused:base_fault"; return; }
  if (b.battery_v < p_.min_battery_v) { reason_ = "arm_refused:low_battery"; return; }
  bus_.enableCommandMode();
  mode_ = "armed"; reason_ = "armed"; armed_since_ = t; standby_pending_ = false;
}

void TracerCore::onEstop(double t, bool on) {
  estop_ = on;
  if (on) beginStop(t, "estop");
}

void TracerCore::onUpstreamLost(double t) { beginStop(t, "upstream_lost"); }

void TracerCore::requestShutdown(double t) { beginStop(t, "shutdown"); }

TracerCore::Tick TracerCore::tick(double t) {
  const BaseState b = bus_.state();
  const bool live = b.t >= 0 && t - b.t <= p_.link_fresh_s + 1e-9;  // base feedback (0x221 ~50 Hz) is current
  // read-only odometry from the base's motion state (Euler, as ROS tracer_base); nothing while the base is quiet
  if (last_t_ >= 0 && t > last_t_ && live) {
    const double dt = t - last_t_;
    x_ += b.v * std::cos(yaw_) * dt; y_ += b.v * std::sin(yaw_) * dt; yaw_ += b.w * dt;
    yaw_ = std::atan2(std::sin(yaw_), std::cos(yaw_));
  }
  if (last_t_ < 0 || t > last_t_) last_t_ = t;
  Tick k;
  if (mode_ == "armed") {
    if (b.t < 0 || t - b.t > p_.base_silent_s) { beginStop(t, "base_silent"); standby_pending_ = true; }
    else if (b.control_mode == 3) beginStop(t, "rc_override");
    else if (b.vehicle_state != 0 || b.error_code != 0) beginStop(t, "base_fault");
    else if (live && b.control_mode != 1 && t - armed_since_ > p_.can_mode_grace_s + 1e-9) beginStop(t, "base_not_in_can_mode");
  }
  if (mode_ == "armed") {
    const bool fresh = live && t - cmd_t_ <= p_.cmd_timeout_s + 1e-9;
    k.v = fresh ? std::clamp(cmd_v_, 0.0, p_.max_v) : 0.0;
    k.w = fresh ? std::clamp(cmd_w_, -p_.max_w, p_.max_w) : 0.0;
    bus_.sendMotion(k.v, k.w);
  } else if (mode_ == "stopping") {
    if (t - stop_since_ < p_.stop_hold_s - 1e-9) {
      bus_.sendMotion(0.0, 0.0);
    } else {
      bus_.requestStandby();
      if (live) standby_pending_ = false;  // the base is listening: this standby got there
      mode_ = "disarmed";
    }
  } else if (standby_pending_ && live) {  // disarmed after base_silent, and the base is back
    standby_pending_ = false;
    if (b.control_mode == 1) bus_.requestStandby();
  }
  k.armed = mode_ == "armed"; k.estop = estop_; k.mode = mode_; k.reason = reason_; k.base = b;
  k.odom_x = x_; k.odom_y = y_; k.odom_yaw = yaw_;
  return k;
}

void TracerCore::shutdown(double t) {
  if (mode_ == "disarmed") return;
  for (int i = 0; i < 3; ++i) bus_.sendMotion(0.0, 0.0);  // the base stops on its own ~0.65 s after the last frame
  bus_.requestStandby();
  mode_ = "disarmed"; reason_ = "shutdown"; stop_since_ = t;
}

}  // namespace tracer_dora
