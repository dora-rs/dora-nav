// TracerCore -- the Tracer chassis logic of tracer_dora_node (Plan 7 design §4.5: the base is not armed at power-up).
//  disarmed : transmits nothing at all (read-only: odometry from the base's motion state is still integrated)
//  arm      : only if the base reported within base_silent_s, vehicle_state 0, error_code 0, not in RC mode (3) and
//             battery >= min_battery_v, and no e-stop -> enableCommandMode() once -> armed
//  armed    : every tick one sendMotion: the latest command if fresher than cmd_timeout_s (v in [0, max_v], |w| <=
//             max_w) and the base feedback is fresher than link_fresh_s, else (0, 0). Zeros on stale feedback matter
//             for a pulled CAN cable: the adapter queues frames and replays them on reconnect, so the queue must end
//             in zeros.
//  stopping : on disarm, e-stop, RC takeover (control_mode 3), base fault, base silent (> base_silent_s), a lost
//             upstream (command channel / gate failed), base not in CAN mode can_mode_grace_s after arming, or
//             shutdown: zeros for stop_hold_s, then requestStandby() once -> disarmed. Re-arming is always explicit.
//             After a base_silent stop the standby probably never reached the base: when the base reports again and
//             is still in CAN mode (1), one more standby (the only frame ever sent while disarmed).
#pragma once

#include <string>

#include "can_bus.h"

namespace tracer_dora {

struct TracerParams {
  std::string port = "can_usb";
  double cmd_timeout_s = 0.5, stop_hold_s = 0.5, max_v = 0.2, max_w = 0.6, min_battery_v = 22.0, base_silent_s = 1.0;
  double link_fresh_s = 0.15, can_mode_grace_s = 1.0;
};

class TracerCore {
 public:
  TracerCore(CanBus& bus, TracerParams p);
  void onCmd(double t, double v, double w);
  void onArm(double t, bool arm);
  void onEstop(double t, bool on);
  void onUpstreamLost(double t);   // an input closed / an upstream node failed: stop if armed
  void requestShutdown(double t);  // Stop event or signal: stop if armed (the caller keeps ticking until disarmed)
  struct Tick {
    bool armed = false, estop = false;
    std::string mode, reason;
    BaseState base;
    double odom_x = 0, odom_y = 0, odom_yaw = 0, v = 0, w = 0;  // v, w: what was sent this tick
  };
  Tick tick(double t);
  void shutdown(double t);  // last resort, no ticks left: 3 zeros + standby at once if not disarmed

 private:
  void beginStop(double t, const std::string& why);
  CanBus& bus_;
  TracerParams p_;
  std::string mode_ = "disarmed", reason_ = "boot";
  bool estop_ = false, standby_pending_ = false;
  double armed_since_ = 0, stop_since_ = 0, cmd_t_ = -1e18, cmd_v_ = 0, cmd_w_ = 0;
  double last_t_ = -1, x_ = 0, y_ = 0, yaw_ = 0;
};

}  // namespace tracer_dora
