#include "poller.h"

#include <chrono>
#include <ctime>

#include "modbus_rtu.h"

namespace wit {

namespace {
double monotonicS() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

Poller::Poller(const std::string& port, int baud, uint8_t slave, int timeout_ms, double reopen_interval_s,
               double stall_reopen_s)
    : port_(port), baud_(baud), timeout_ms_(timeout_ms), slave_(slave), reopen_interval_s_(reopen_interval_s),
      stall_reopen_s_(stall_reopen_s) {}

std::optional<ImuSample> Poller::pollOnce() {
  timing_.reset();
  if (!sp_.isOpen()) {
    const double now = monotonicS();
    if (now - last_open_try_ < reopen_interval_s_) return std::nullopt;
    last_open_try_ = now;
    if (!sp_.open(port_, baud_)) {
      ++c_.open_failures;
      return std::nullopt;
    }
    last_valid_ = now;                              // the stall clock starts at the open
  }
  sp_.flushInput();                                 // nothing late from an earlier request is read as this answer
  PollTiming timing;
  timing.mono_before_ns=dora_nav::source::clock_ns(CLOCK_MONOTONIC);
  timing.realtime_before_ns=dora_nav::source::clock_ns(CLOCK_REALTIME);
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
  timing.realtime_receipt_ns=dora_nav::source::clock_ns(CLOCK_REALTIME);
  timing.mono_after_ns=dora_nav::source::clock_ns(CLOCK_MONOTONIC);
  const double t = timing.realtime_receipt_ns*1e-9; // legacy algorithm clock only
  if (frame.empty()) { ++c_.timeouts; return stalled(); }
  std::vector<int16_t> regs;
  switch (modbus::parseReadResponse(frame, slave_, kRegisterCount, regs)) {
    case modbus::Err::Ok: timing_=timing;last_valid_=monotonicS();return fromRegisters(regs, t);
    case modbus::Err::BadCrc: ++c_.bad_crc; break;
    case modbus::Err::BadSlave: ++c_.bad_slave; break;
    default: ++c_.short_frames; break;              // Short, BadFunction (an exception reply), BadLength
  }
  return stalled();
}

// No valid answer on an open port for stall_reopen_s: close it and reopen on the next poll (not after the unplug
// interval). A USB-serial adapter whose bulk-in endpoint stalled (ch341: "urb stopped: -32", EPIPE) stays
// enumerated and accepts writes, but the open file never receives another byte; a new open() resubmits the read
// URBs. Seen on the Hunter SE on 2026-12-10 after ~15 min idle: the IMU stream stopped for good, super_lio stopped
// with it (loc_trust lio:2) until the dataflow was restarted.
std::nullopt_t Poller::stalled() {
  if (stall_reopen_s_ > 0 && sp_.isOpen() && monotonicS() - last_valid_ >= stall_reopen_s_) {
    sp_.close();
    ++c_.stall_reopens;
    last_open_try_ = -1e18;
  }
  return std::nullopt;
}

}  // namespace wit
