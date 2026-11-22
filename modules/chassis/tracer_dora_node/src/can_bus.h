// CanBus -- everything tracer_dora_node does to the base goes through this (the real one wraps ugv_sdk, tests fake it).
#pragma once

#include <string>

namespace tracer_dora {

// Latest base report. t = when the last system-state frame (0x211) arrived on this node's clock, < 0 = never.
// control_mode 0 standby / 1 CAN / 2 UART / 3 RC; vehicle_state 0 normal / 1 e-stop / 2 exception.
struct BaseState {
  double t = -1;
  int control_mode = -1, vehicle_state = -1, error_code = 0;
  double battery_v = 0, v = 0, w = 0;
};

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
