// TracerCore with a fake CanBus that records every call: read-only until armed, arm preflight, 50 Hz commands with
// caps and a command timeout, and the safe way out (zeros for stop_hold_s, then standby, then silence) on disarm,
// e-stop, RC takeover, base fault, base silence and shutdown.
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "tracer_core.h"

using namespace tracer_dora;

namespace {
struct FakeBus : CanBus {
  BaseState st;
  std::vector<std::string> calls;  // "mode", "standby", "motion"
  std::vector<std::pair<double, double>> motions;
  bool connect(const std::string&) override { return true; }
  void enableCommandMode() override { calls.push_back("mode"); }
  void requestStandby() override { calls.push_back("standby"); }
  void sendMotion(double v, double w) override { calls.push_back("motion"); motions.push_back({v, w}); }
  BaseState state() override { return st; }
  int count(const std::string& c) const { int n = 0; for (const auto& x : calls) n += x == c; return n; }
};
double tk(int k) { return std::round(k * 0.02 * 1e6) / 1e6; }  // 50 Hz ticks
// A healthy base in standby whose status keeps arriving (t follows the clock).
void healthy(FakeBus& b, double t) { b.st.t = t; b.st.control_mode = 0; b.st.vehicle_state = 0; b.st.error_code = 0; b.st.battery_v = 25.0; }
// Tick k0..k1-1 with a healthy base and (optionally) a fresh command (0.15, 0.1) every tick.
void run(TracerCore& c, FakeBus& b, int k0, int k1, bool cmd = true) {
  for (int k = k0; k < k1; ++k) { healthy(b, tk(k)); if (cmd) c.onCmd(tk(k), 0.15, 0.1); c.tick(tk(k)); }
}
TracerCore armed(FakeBus& b) {
  TracerCore c(b, TracerParams{});
  healthy(b, 0.0); c.tick(0.0);
  c.onArm(0.0, true);
  return c;
}
}  // namespace

TEST(TracerCore, UnarmedNeverTransmits) {
  FakeBus b; TracerCore c(b, TracerParams{});
  run(c, b, 0, 200);
  EXPECT_TRUE(b.calls.empty());
  EXPECT_EQ(c.tick(tk(200)).mode, "disarmed");
}

TEST(TracerCore, ArmEnablesCommandModeOnceThenStreams) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 51);
  EXPECT_EQ(b.count("mode"), 1); EXPECT_EQ(b.calls.front(), "mode");
  EXPECT_EQ(b.count("motion"), 50);
  EXPECT_DOUBLE_EQ(b.motions.back().first, 0.15); EXPECT_DOUBLE_EQ(b.motions.back().second, 0.1);
}

TEST(TracerCore, ArmTwiceSendsModeOnce) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10); c.onArm(tk(10), true); run(c, b, 10, 20);
  EXPECT_EQ(b.count("mode"), 1);
}

TEST(TracerCore, ArmRefusedOnFaultRcLowBatteryOrNoState) {
  struct Case { const char* name; void (*set)(BaseState&); const char* reason; };
  for (const Case& cs : {Case{"fault", [](BaseState& s) { s.error_code = 0x8000; }, "arm_refused:base_fault"},
                         Case{"rc", [](BaseState& s) { s.control_mode = 3; }, "arm_refused:rc_mode"},
                         Case{"battery", [](BaseState& s) { s.battery_v = 21.5; }, "arm_refused:low_battery"},
                         Case{"no_state", [](BaseState& s) { s.t = -1; }, "arm_refused:no_base_state"}}) {
    FakeBus b; TracerCore c(b, TracerParams{});
    healthy(b, 0.0); cs.set(b.st);
    c.onArm(0.0, true);
    const auto k = c.tick(0.02);
    EXPECT_TRUE(b.calls.empty()) << cs.name;
    EXPECT_FALSE(k.armed) << cs.name; EXPECT_EQ(k.reason, cs.reason) << cs.name;
  }
}

TEST(TracerCore, StaleCmdSendsZeros) {
  FakeBus b; TracerCore c = armed(b);
  c.onCmd(0.0, 0.15, 0.1);
  for (int k = 1; k <= 30; ++k) { healthy(b, tk(k)); c.tick(tk(k)); }  // no new command after t = 0
  EXPECT_DOUBLE_EQ(b.motions[20].first, 0.15);       // t = 0.42 s: still fresh
  EXPECT_DOUBLE_EQ(b.motions.back().first, 0.0);     // t = 0.60 s: older than 0.5 s
  EXPECT_DOUBLE_EQ(b.motions.back().second, 0.0);
  EXPECT_EQ(c.tick(tk(31)).mode, "armed");
}

TEST(TracerCore, ClampsSpeedNoReverse) {
  FakeBus b; TracerCore c = armed(b);
  healthy(b, 0.02); c.onCmd(0.02, 0.5, -1.0); c.tick(0.02);
  EXPECT_DOUBLE_EQ(b.motions.back().first, 0.2); EXPECT_DOUBLE_EQ(b.motions.back().second, -0.6);
  healthy(b, 0.04); c.onCmd(0.04, -0.1, 0.0); c.tick(0.04);
  EXPECT_DOUBLE_EQ(b.motions.back().first, 0.0);
}

TEST(TracerCore, DisarmSendsZerosThenStandbyThenSilence) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  const size_t before = b.calls.size();
  c.onArm(tk(10), false);
  run(c, b, 10, 60);
  std::vector<std::string> after(b.calls.begin() + static_cast<long>(before), b.calls.end());
  int zeros = 0;
  for (size_t i = 0; i < after.size() && after[i] == "motion"; ++i) ++zeros;
  EXPECT_EQ(zeros, 25);                          // 0.5 s of zeros at 50 Hz
  ASSERT_EQ(after.size(), 26u);                  // ... then exactly one standby, then nothing
  EXPECT_EQ(after.back(), "standby");
  for (size_t i = b.motions.size() - 25; i < b.motions.size(); ++i) { EXPECT_DOUBLE_EQ(b.motions[i].first, 0.0); EXPECT_DOUBLE_EQ(b.motions[i].second, 0.0); }
  EXPECT_EQ(c.tick(tk(60)).mode, "disarmed");
}

TEST(TracerCore, DisarmWhenDisarmedIsSilent) {
  FakeBus b; TracerCore c(b, TracerParams{});
  healthy(b, 0.0); c.onArm(0.0, false); run(c, b, 0, 50);
  EXPECT_TRUE(b.calls.empty());
}

TEST(TracerCore, EstopDisarmsAndArmIgnoredWhileHeld) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 5);
  c.onEstop(tk(5), true);
  run(c, b, 5, 40);
  EXPECT_EQ(b.calls.back(), "standby");
  const size_t n = b.calls.size();
  c.onArm(tk(40), true); run(c, b, 40, 50);
  EXPECT_EQ(b.calls.size(), n);                  // arm ignored while the e-stop is held
  EXPECT_EQ(c.tick(tk(50)).reason, "arm_refused:estop");
  c.onEstop(tk(51), false); run(c, b, 51, 60);
  EXPECT_EQ(b.calls.size(), n);                  // releasing does not re-arm
}

TEST(TracerCore, RcTakeoverDisarms) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 5);
  for (int k = 5; k < 40; ++k) { healthy(b, tk(k)); b.st.control_mode = 3; c.onCmd(tk(k), 0.15, 0.0); c.tick(tk(k)); }
  EXPECT_EQ(b.calls.back(), "standby");
  EXPECT_EQ(c.tick(tk(40)).reason, "rc_override");
}

TEST(TracerCore, RcReleaseStaysDisarmed) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 5);
  for (int k = 5; k < 40; ++k) { healthy(b, tk(k)); b.st.control_mode = 3; c.tick(tk(k)); }
  const size_t n = b.calls.size();
  for (int k = 40; k < 80; ++k) { healthy(b, tk(k)); b.st.control_mode = 1; c.onCmd(tk(k), 0.15, 0.0); c.tick(tk(k)); }
  EXPECT_EQ(b.calls.size(), n);
  EXPECT_EQ(c.tick(tk(80)).mode, "disarmed");
}

TEST(TracerCore, BaseSilentDisarms) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 51);                              // status until t = 1.0
  for (int k = 51; k <= 103; ++k) { c.onCmd(tk(k), 0.15, 0.0); c.tick(tk(k)); }  // status stuck at 1.0, ticks to 2.06
  EXPECT_EQ(c.tick(tk(104)).reason, "base_silent");
  EXPECT_NE(c.tick(tk(105)).mode, "armed");
}

TEST(TracerCore, ShutdownWhileArmedSendsZerosThenStandby) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  const size_t before = b.motions.size();
  c.shutdown(tk(10));
  ASSERT_GT(b.motions.size(), before);
  for (size_t i = before; i < b.motions.size(); ++i) EXPECT_DOUBLE_EQ(b.motions[i].first, 0.0);
  EXPECT_EQ(b.calls.back(), "standby");
  FakeBus b2; TracerCore c2(b2, TracerParams{});
  c2.shutdown(0.0);
  EXPECT_TRUE(b2.calls.empty());                 // nothing when not armed
}

TEST(TracerCore, OdomIntegrates) {
  FakeBus b; TracerCore c(b, TracerParams{});
  for (int k = 0; k <= 50; ++k) { healthy(b, tk(k)); b.st.v = 0.2; b.st.w = 0.0; c.tick(tk(k)); }
  auto o = c.tick(tk(50));
  EXPECT_NEAR(o.odom_x, 0.2, 1e-6); EXPECT_NEAR(o.odom_yaw, 0.0, 1e-9);
  for (int k = 51; k <= 100; ++k) { healthy(b, tk(k)); b.st.v = 0.0; b.st.w = 0.5; c.tick(tk(k)); }
  o = c.tick(tk(100));
  EXPECT_NEAR(o.odom_yaw, 0.5, 1e-6);
  EXPECT_TRUE(b.calls.empty());                  // reading odometry transmits nothing
}
