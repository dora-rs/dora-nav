// One Modbus read of the HWT9073's accel + gyro registers per pollOnce(); reopens the port after an unplug, and
// after stall_reopen_s without a valid answer on an open port (a stalled USB-serial read endpoint).
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "serial_port.h"
#include "wit_hwt9073.h"
#include "execution_source.h"

namespace wit {

// Below loc_trust's lio_health.stale_s (0.5 s): a reopen after a stall leaves an IMU gap of ~0.31 s, so super_lio's odom
// stays fresh enough for loc_trust; at 200 Hz polling it is ~60 failed polls in a row, never a normal hiccup.
constexpr double kStallReopenS = 0.3;

struct Counters {
  uint64_t timeouts = 0, bad_crc = 0, bad_slave = 0, short_frames = 0, open_failures = 0;
  uint64_t stall_reopens = 0;   // the port was open but gave no valid answer for stall_reopen_s: closed, reopened
};

class Poller {
 public:
  Poller(const std::string& port, int baud, uint8_t slave, int timeout_ms, double reopen_interval_s = 1.0,
         double stall_reopen_s = kStallReopenS);
  double stallReopenS() const { return stall_reopen_s_; }
  // A sample, or nullopt (no answer, a bad frame, or the port is not open; each counted). Never a stale sample.
  std::optional<ImuSample> pollOnce();
  const Counters& counters() const { return c_; }
  const std::optional<PollTiming>& lastTiming() const { return timing_; }

 private:
  std::string port_;
  int baud_, timeout_ms_;
  uint8_t slave_;
  double reopen_interval_s_, last_open_try_ = -1e18;
  double stall_reopen_s_, last_valid_ = 0;
  std::nullopt_t stalled();
  SerialPort sp_;
  Counters c_;
  std::optional<PollTiming> timing_;
};

}  // namespace wit
