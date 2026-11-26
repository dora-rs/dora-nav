// Go2Core -- the chassis contract logic of go2_twist_dora_node (docs/CHASSIS_CONTRACT.md, legged robots: e-stop =
// stop walking and stand; killing the process does not stop the robot, so every stop is sent as StopMove).
//  disarmed : sends nothing, except the boot StopMove and the resend after base_silent (below)
//  arm      : only if /lf/sportmodestate is fresher than link_fresh_s, nobody operates the remote, the Go2 is in a
//             walkable state (mode in walk_modes and error_code in walk_error_codes: a whitelist), the battery report
//             is fresher than base_silent_s with soc >= min_battery_soc, and no e-stop -> armed. Nothing is sent on
//             arm: the Go2 must already stand in its walk state (error_code 100); the node never switches its mode.
//  armed    : every tick, with a command fresher than cmd_timeout_s and fresh feedback: Move(v, 0, w), v clamped to
//             [-max_v, max_v], w to [-max_w, max_w] (no lateral speed ever). Otherwise (command timeout, feedback
//             older than link_fresh_s): StopMove every tick for as long as it stays armed (contract rule 2).
//  stopping : on disarm, e-stop, a non-walkable state (base_fault), feedback older than base_silent_s (base_silent),
//             a lost upstream or shutdown: StopMove every tick for stop_hold_s (the motion service reads best-effort,
//             keep-last 1: one request can get lost), then disarmed and silent (no fight with the remote or the App).
//             On a remote takeover (rc_override) only rc_stop_ticks StopMoves: the service keeps only the latest
//             request, so a long series could override the operator's sticks. Re-arming is always explicit.
//  Two StopMove series while disarmed, each stop_hold_s long, each sent only on ticks when nobody operates the remote
//  and started only when nobody does:
//   - boot: once per process, from the first tick with fresh reports, a walkable state and the remote idle (only
//     then can the Go2 still be executing a Move a crashed or killed predecessor left); skipped once armed before.
//   - resend: after a base_silent stop the StopMoves probably never reached the robot; when its reports come back.
#pragma once

#include <string>
#include <vector>

#include "sport_link.h"

namespace go2_twist {

// No defaults here on purpose: the node takes every value from its config (config/go2_twist_default.json, max_v /
// max_w from the robot profile), so there is no second copy. Zero caps never move the robot.
struct Go2Params {
  double cmd_timeout_s = 0, stop_hold_s = 0, max_v = 0, max_w = 0;
  double link_fresh_s = 0, base_silent_s = 0;
  int min_battery_soc = 101;          // > 100: never ready
  double rc_deadzone = 0, rc_hold_s = 0;
  int rc_stop_ticks = 0;              // StopMoves on a remote takeover
  std::vector<int> walk_modes;        // empty: never walkable
  std::vector<long> walk_error_codes;
};

class Go2Core {
 public:
  Go2Core(SportLink& link, Go2Params p);
  void onCmd(double t, double v, double w);
  void onArm(double t, bool arm);
  void onEstop(double t, bool on);
  void onUpstreamLost(double t);   // an input closed / an upstream node failed: stop if armed
  void requestShutdown(double t);  // Stop event or signal: stop if armed (the caller keeps ticking until disarmed)
  struct Tick {
    bool armed = false, estop = false, fresh = false, walkable = false, rc_active = false;
    std::string mode, reason;
    Feedback fb;
    double feedback_age_s = -1;      // < 0: no report yet
    std::string sent;                // what went to the robot this tick: "", "move" or "stop_move"
    double v = 0, w = 0;             // the Move's speeds
  };
  Tick tick(double t);
  void shutdown(double t);  // last resort, no ticks left: 3 StopMoves at once if not disarmed

  bool walkable(const Feedback& fb) const;
  bool rcActive(const Feedback& fb, double t) const;

 private:
  void beginStop(double t, const std::string& why);
  SportLink& link_;
  Go2Params p_;
  std::string mode_ = "disarmed", reason_ = "boot", stop_why_;
  bool estop_ = false, boot_done_ = false, resend_pending_ = false;
  int stop_ticks_ = 0;
  double stop_since_ = 0, boot_since_ = -1, resend_since_ = -1, cmd_t_ = -1e18, cmd_v_ = 0, cmd_w_ = 0;
};

}  // namespace go2_twist
