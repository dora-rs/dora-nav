// wit::Poller against a fake HWT9073 on a pseudo terminal (Hunter SE plan 1, Task 1.4; Review Focus 3 and 4).
#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include "modbus_rtu.h"
#include "poller.h"

namespace {

enum class Mode { Valid, BadCrc, Silent };

// The sensor side of a pty: answers each 8-byte read request of slave 0x50 according to `mode`.
class FakeSensor {
 public:
  FakeSensor() {
    master_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_ < 0 || grantpt(master_) != 0 || unlockpt(master_) != 0) std::abort();
    slave_ = ptsname(master_);
    thread_ = std::thread([this] { run(); });
  }
  ~FakeSensor() { close_master(); }
  void close_master() {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    if (master_ >= 0) ::close(master_);
    master_ = -1;
  }
  const std::string& slave() const { return slave_; }
  std::atomic<Mode> mode{Mode::Valid};

 private:
  void run() {
    std::vector<uint8_t> buf;
    while (!stop_) {
      pollfd p{master_, POLLIN, 0};
      if (::poll(&p, 1, 10) <= 0 || !(p.revents & POLLIN)) continue;
      uint8_t b[64];
      const ssize_t n = ::read(master_, b, sizeof b);
      if (n <= 0) continue;
      buf.insert(buf.end(), b, b + n);
      while (buf.size() >= 8) {
        std::vector<uint8_t> req(buf.begin(), buf.begin() + 8);
        buf.erase(buf.begin(), buf.begin() + 8);
        if (req[0] != 0x50 || req[1] != 0x03) continue;
        if (mode == Mode::Silent) continue;
        std::vector<uint8_t> f = {0x50, 0x03, 12};
        for (int16_t r : {2048, 0, 0, 0, 0, 1638}) {
          f.push_back(static_cast<uint8_t>(static_cast<uint16_t>(r) >> 8));
          f.push_back(static_cast<uint8_t>(static_cast<uint16_t>(r) & 0xFF));
        }
        uint16_t crc = modbus::crc16(f.data(), f.size());
        if (mode == Mode::BadCrc) crc ^= 0xFFFF;
        f.push_back(crc & 0xFF);
        f.push_back(crc >> 8);
        if (::write(master_, f.data(), f.size()) < 0) return;
      }
    }
  }
  int master_ = -1;
  std::string slave_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace

TEST(Poller, PtyHappyPath) {
  FakeSensor s;
  wit::Poller p(s.slave(), 115200, 0x50, 50, 0.0);
  for (int i = 0; i < 5; ++i) {
    const auto sample = p.pollOnce();
    ASSERT_TRUE(sample.has_value()) << "poll " << i;
    ASSERT_TRUE(p.lastTiming());
    EXPECT_LT(p.lastTiming()->mono_before_ns,p.lastTiming()->mono_after_ns);
    EXPECT_GT(p.lastTiming()->realtime_receipt_ns,1600000000000000000ULL);
    EXPECT_NEAR(sample->acc[0], 1.0, 1e-9);
    EXPECT_GT(sample->t, 1.6e9);   // host wall clock (CLOCK_REALTIME), seconds
  }
  const auto& c = p.counters();
  EXPECT_EQ(c.timeouts + c.bad_crc + c.bad_slave + c.short_frames + c.open_failures, 0u);
}

TEST(Poller, PtyTimeoutAndBadCrc) {  // Review Focus 3: errors are counted, no sample comes out of a bad frame
  FakeSensor s;
  wit::Poller p(s.slave(), 115200, 0x50, 50, 0.0);
  ASSERT_TRUE(p.pollOnce().has_value());
  s.mode = Mode::Silent;
  EXPECT_FALSE(p.pollOnce().has_value());
  EXPECT_FALSE(p.lastTiming());
  EXPECT_EQ(p.counters().timeouts, 1u);
  s.mode = Mode::BadCrc;
  EXPECT_FALSE(p.pollOnce().has_value());
  EXPECT_FALSE(p.lastTiming());
  EXPECT_EQ(p.counters().bad_crc, 1u);
  s.mode = Mode::Valid;
  const auto sample = p.pollOnce();
  ASSERT_TRUE(sample.has_value());
  EXPECT_NEAR(sample->gyr[2], 1.7450, 1e-3);
}

TEST(Poller, ReopensAfterUnplug) {  // Review Focus 4: the device goes away and comes back; no exit, no stale sample
  char dir_tmpl[] = "/tmp/wit_pty_XXXXXX";
  const std::string dir = mkdtemp(dir_tmpl);
  const std::string link = dir + "/imu";
  auto s1 = std::make_unique<FakeSensor>();
  ASSERT_EQ(::symlink(s1->slave().c_str(), link.c_str()), 0);
  wit::Poller p(link, 115200, 0x50, 50, 0.0);
  ASSERT_TRUE(p.pollOnce().has_value());

  s1->close_master();                              // unplugged
  EXPECT_FALSE(p.pollOnce().has_value());
  EXPECT_FALSE(p.pollOnce().has_value());          // reopening fails while nothing is there
  EXPECT_GE(p.counters().open_failures, 1u);

  FakeSensor s2;                                   // plugged back in (maybe another /dev/pts number)
  ::unlink(link.c_str());
  ASSERT_EQ(::symlink(s2.slave().c_str(), link.c_str()), 0);
  std::optional<wit::ImuSample> sample;
  for (int i = 0; i < 3 && !sample; ++i) sample = p.pollOnce();
  ASSERT_TRUE(sample.has_value());
  EXPECT_NEAR(sample->acc[0], 1.0, 1e-9);
  ::unlink(link.c_str());
  ::rmdir(dir.c_str());
}

// The Hunter SE on 2026-12-10 (hunter-nav log 20261210_160835): after ~15 min idle the CH340 adapter's bulk-in
// endpoint stalled (kernel: "ch341-uart ttyUSB0: usb_serial_generic_read_bulk_callback - urb stopped: -32"). The
// device stayed enumerated and writes still went out, but the open file description never received another byte;
// only a new open() (the dataflow restart) brought the answers back. Modelled here: the old pty stays present and
// silent, and the path now leads to a sensor that answers; the poller has to leave the old fd by itself.
TEST(Poller, ReopensAfterStallWhileDevicePresent) {
  char dir_tmpl[] = "/tmp/wit_pty_XXXXXX";
  const std::string dir = mkdtemp(dir_tmpl);
  const std::string link = dir + "/imu";
  FakeSensor stalled;
  ASSERT_EQ(::symlink(stalled.slave().c_str(), link.c_str()), 0);
  wit::Poller p(link, 115200, 0x50, 5, 1.0, 0.2);   // timeout 5 ms, reopen interval 1 s, stall after 0.2 s
  ASSERT_TRUE(p.pollOnce().has_value());

  stalled.mode = Mode::Silent;                     // the old fd gets nothing back from now on
  FakeSensor fresh;                                // what a new open() of the same path reaches
  ::unlink(link.c_str());
  ASSERT_EQ(::symlink(fresh.slave().c_str(), link.c_str()), 0);

  std::optional<wit::ImuSample> sample;
  const auto t0 = std::chrono::steady_clock::now();
  while (!sample && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(2)) sample = p.pollOnce();
  ASSERT_TRUE(sample.has_value()) << "still on the stalled fd after 2 s";
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_GE(took, 0.2);                            // not before the stall time
  EXPECT_LT(took, 0.9);                            // reopened at once, not after the 1 s unplug interval
  EXPECT_EQ(p.counters().stall_reopens, 1u);
  EXPECT_EQ(p.counters().open_failures, 0u);
  EXPECT_NEAR(sample->acc[0], 1.0, 1e-9);
  ::unlink(link.c_str());
  ::rmdir(dir.c_str());
}

TEST(Poller, ShortSilenceKeepsThePortOpen) {       // a few lost answers are only timeouts, no reopen
  FakeSensor s;
  wit::Poller p(s.slave(), 115200, 0x50, 5, 1.0, 0.5);
  ASSERT_TRUE(p.pollOnce().has_value());
  s.mode = Mode::Silent;
  for (int i = 0; i < 10; ++i) EXPECT_FALSE(p.pollOnce().has_value());   // ~50 ms < 0.5 s
  s.mode = Mode::Valid;
  ASSERT_TRUE(p.pollOnce().has_value());
  EXPECT_EQ(p.counters().stall_reopens, 0u);
  EXPECT_GE(p.counters().timeouts, 10u);
}

TEST(Poller, StallReopenCanBeTurnedOff) {          // stall_reopen_s <= 0: the old behaviour, stays on the fd
  FakeSensor s;
  wit::Poller p(s.slave(), 115200, 0x50, 5, 1.0, 0.0);
  ASSERT_TRUE(p.pollOnce().has_value());
  s.mode = Mode::Silent;
  const auto t0 = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(300)) EXPECT_FALSE(p.pollOnce().has_value());
  EXPECT_EQ(p.counters().stall_reopens, 0u);
}
