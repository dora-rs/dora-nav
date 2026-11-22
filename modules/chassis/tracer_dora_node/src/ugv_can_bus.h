// UgvCanBus -- the real CanBus: ugv_sdk TracerRobot (AGX_V2) for listening, 0x421#01 and 0x111, plus a raw SocketCAN
// socket for the standby request 0x421 with mode 0 (8 bytes, as the SDK encodes 0x421; ugv_sdk has no call for it).
#pragma once

#include <chrono>
#include <memory>
#include <string>

#include "can_bus.h"

namespace westonrobot { class TracerRobot; }

namespace tracer_dora {

class UgvCanBus : public CanBus {
 public:
  explicit UgvCanBus(std::chrono::steady_clock::time_point t0);  // t0: the node clock's zero (BaseState::t is relative)
  ~UgvCanBus() override;
  bool connect(const std::string& port) override;  // opens the SDK listener and the raw socket; transmits nothing
  void enableCommandMode() override;
  void requestStandby() override;
  void sendMotion(double v, double w) override;
  BaseState state() override;

 private:
  std::chrono::steady_clock::time_point t0_;
  std::unique_ptr<westonrobot::TracerRobot> robot_;
  int raw_ = -1;
};

}  // namespace tracer_dora
