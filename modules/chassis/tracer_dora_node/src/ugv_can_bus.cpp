#include "ugv_can_bus.h"

#include <cstring>
#include <iostream>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "ugv_sdk/mobile_robot/tracer_robot.hpp"

namespace tracer_dora {

UgvCanBus::UgvCanBus(std::chrono::steady_clock::time_point t0) : t0_(t0) {}

UgvCanBus::~UgvCanBus() { if (raw_ >= 0) close(raw_); }

bool UgvCanBus::connect(const std::string& port) {
  robot_ = std::make_unique<westonrobot::TracerRobot>(ProtocolVersion::AGX_V2);
  if (!robot_->Connect(port)) return false;
  raw_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (raw_ < 0) return false;
  can_filter none{};  // this socket only transmits: receive nothing
  setsockopt(raw_, SOL_CAN_RAW, CAN_RAW_FILTER, &none, 0);
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, port.c_str(), IFNAMSIZ - 1);
  if (ioctl(raw_, SIOCGIFINDEX, &ifr) < 0) return false;
  sockaddr_can addr{};
  addr.can_family = AF_CAN; addr.can_ifindex = ifr.ifr_ifindex;
  return bind(raw_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) == 0;
}

void UgvCanBus::enableCommandMode() { robot_->EnableCommandedMode(); }

void UgvCanBus::requestStandby() {
  can_frame f{};
  f.can_id = 0x421; f.can_dlc = 8;  // byte 0 = control mode 0 (standby), rest reserved 0 -- same layout as the SDK's 0x421
  if (raw_ < 0 || write(raw_, &f, sizeof f) != static_cast<ssize_t>(sizeof f)) std::cerr << "[tracer_dora] standby request not sent\n";
}

void UgvCanBus::sendMotion(double v, double w) { robot_->SetMotionCommand(v, w); }

BaseState UgvCanBus::state() {
  BaseState b;
  const auto s = robot_->GetRobotState();
  if (s.time_stamp.time_since_epoch().count() == 0) return b;  // nothing received yet
  b.t = std::chrono::duration<double>(s.time_stamp - t0_).count();
  b.control_mode = s.system_state.control_mode; b.vehicle_state = s.system_state.vehicle_state;
  b.error_code = s.system_state.error_code; b.battery_v = s.system_state.battery_voltage;
  b.v = s.motion_state.linear_velocity; b.w = s.motion_state.angular_velocity;
  return b;
}

}  // namespace tracer_dora
