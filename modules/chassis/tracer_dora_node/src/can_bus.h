// CanBus -- everything tracer_dora_node does to the base goes through this (the real one wraps ugv_sdk, tests fake it).
#pragma once

#include <string>

namespace tracer_dora {

// Latest base report. t = when the last frame from the base arrived on this node's clock (< 0 = never): ugv_sdk stamps
// any of 0x211 (system state, 5 Hz), 0x221 (motion, ~50 Hz), 0x231, 0x241 and the motion-mode frame, so t says the link
// is alive; the 0x211 fields (control_mode ... battery_v) can be up to ~0.2 s older than t.
// control_mode 0 standby / 1 CAN / 2 UART / 3 RC (ugv_sdk agilex_types.h AgxControlMode, the Tracer's 0x211; -1 =
// no report yet); vehicle_state 0 normal / 1 e-stop / 2 exception.
constexpr int kControlModeRc = 3;
struct BaseState {
  double t = -1;
  int control_mode = -1, vehicle_state = -1, error_code = 0;
  double battery_v = 0, v = 0, w = 0;
};
// The remote control has taken over (control_mode 3).
inline bool rcTakeover(const BaseState& b) { return b.control_mode == kControlModeRc; }

class CanBus {
 public:
  virtual ~CanBus() = default;
  virtual bool connect(const std::string& port) = 0;   // listen only, transmits nothing
  virtual void enableCommandMode() = 0;                 // 0x421#01
  virtual void requestStandby() = 0;                    // 0x421#00
  virtual void sendMotion(double v, double w) = 0;      // 0x111
  virtual BaseState state() = 0;
};

}  // namespace tracer_dora
