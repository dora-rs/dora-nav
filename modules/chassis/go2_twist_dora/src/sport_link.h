// SportLink -- everything go2_twist_dora_node does to the Go2 goes through this (RosSportLink is the rclcpp one,
// the unit tests fake it). The Go2 facts behind it: ~/Public/go2_project/docs/go2-hardware-link-brief.md.
#pragma once

#include <cstdint>

namespace go2_twist {

// Sport API ids (unitree-go2-slam-toolbox go2_twist_bridge/include/sport_model.hpp). The node sends only these two:
// never Damp (1001) or StandDown (1005), which make the robot lie down or go limp.
constexpr int64_t kApiStopMove = 1003;
constexpr int64_t kApiMove = 1008;

// Latest reports from the Go2. Every *_t is when the last message of that topic arrived, on the node's clock
// (seconds since the node started; < 0 = never).
struct Feedback {
  // /lf/sportmodestate (20 Hz on the robot): the link's freshness, the walk state and the odometry
  double sport_t = -1;
  uint32_t error_code = 0;   // a state code, not a fault code: 100 = can walk (observed 2026-11-26)
  int mode = -1, gait_type = -1;
  double body_height = 0, position[3] = {0, 0, 0}, velocity[3] = {0, 0, 0}, yaw_speed = 0;
  double quat_wxyz[4] = {1, 0, 0, 0};  // imu_state.quaternion, w first
  // /lf/lowstate: bms_state.soc in %
  double low_t = -1;
  int soc = -1;
  // /wirelesscontroller, the last frame: sent only while someone operates the remote (~20 Hz), then 10 all-zero
  // frames (~0.45 s), then nothing
  double rc_t = -1;
  double rc_sticks[4] = {0, 0, 0, 0};  // lx, ly, rx, ry
  unsigned rc_keys = 0;
};

class SportLink {
 public:
  virtual ~SportLink() = default;
  // /api/sport/request, api 1008, parameter {"x": vx, "y": vy, "z": wz}
  virtual void sendMove(double vx, double vy, double wz) = 0;
  // /api/sport/request, api 1003: stop walking, keep standing
  virtual void sendStopMove() = 0;
  virtual Feedback feedback() = 0;
};

}  // namespace go2_twist
