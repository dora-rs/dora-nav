#include "poller.h"

#include <chrono>
#include <ctime>

#include "modbus_rtu.h"

namespace wit {

namespace {
double monotonicS() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double wallS() {
  timespec ts{};
  clock_gettime(CLOCK_REALTIME, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}
}  // namespace

Poller::Poller(const std::string& port, int baud, uint8_t slave, int timeout_ms, double reopen_interval_s)
    : port_(port), baud_(baud), timeout_ms_(timeout_ms), slave_(slave), reopen_interval_s_(reopen_interval_s) {}

std::optional<ImuSample> Poller::pollOnce() {
  if (!sp_.isOpen()) {
    const double now = monotonicS();
    if (now - last_open_try_ < reopen_interval_s_) return std::nullopt;
    last_open_try_ = now;
    if (!sp_.open(port_, baud_)) {
      ++c_.open_failures;
      return std::nullopt;
    }
  }
  sp_.flushInput();                                 // nothing late from an earlier request is read as this answer
  if (!sp_.writeAll(modbus::readRequest(slave_, kFirstRegister, kRegisterCount))) {
    sp_.close();                                    // the device is gone; reopen on a later poll
    return std::nullopt;
  }
  std::vector<uint8_t> frame;
  const size_t want = 5 + 2u * kRegisterCount;
  if (!sp_.readUpTo(want, timeout_ms_, frame)) {
    sp_.close();
    return std::nullopt;
  }
  const double t = wallS();
  if (frame.empty()) { ++c_.timeouts; return std::nullopt; }
  std::vector<int16_t> regs;
  switch (modbus::parseReadResponse(frame, slave_, kRegisterCount, regs)) {
    case modbus::Err::Ok: return fromRegisters(regs, t);
    case modbus::Err::BadCrc: ++c_.bad_crc; break;
    case modbus::Err::BadSlave: ++c_.bad_slave; break;
    default: ++c_.short_frames; break;              // Short, BadFunction (an exception reply), BadLength
  }
  return std::nullopt;
}

}  // namespace wit
