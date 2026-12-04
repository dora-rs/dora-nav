// One Modbus read of the HWT9073's accel + gyro registers per pollOnce(); reopens the port after an unplug.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "serial_port.h"
#include "wit_hwt9073.h"
#include "execution_source.h"

namespace wit {

struct Counters {
  uint64_t timeouts = 0, bad_crc = 0, bad_slave = 0, short_frames = 0, open_failures = 0;
};

class Poller {
 public:
  Poller(const std::string& port, int baud, uint8_t slave, int timeout_ms, double reopen_interval_s = 1.0);
  // A sample, or nullopt (no answer, a bad frame, or the port is not open; each counted). Never a stale sample.
  std::optional<ImuSample> pollOnce();
  const Counters& counters() const { return c_; }
  const std::optional<PollTiming>& lastTiming() const { return timing_; }

 private:
  std::string port_;
  int baud_, timeout_ms_;
  uint8_t slave_;
  double reopen_interval_s_, last_open_try_ = -1e18;
  SerialPort sp_;
  Counters c_;
  std::optional<PollTiming> timing_;
};

}  // namespace wit
