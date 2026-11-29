// TracerCore with a fake CanBus that records every call: read-only until armed, arm preflight, 50 Hz commands with
// caps and a command timeout, and the safe way out (zeros for stop_hold_s, then standby, then silence) on disarm,
// e-stop, RC takeover, base fault, base silence and shutdown.
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "tracer_core.h"
#include "estop_message.h"
#include "state_message.h"

using namespace tracer_dora;

namespace {
// The base enters CAN mode on 0x421#01 (unless mode_switch_works is false: the frame got lost) and leaves it on 0x421#00.
struct FakeBus : CanBus {
  BaseState st;
  bool can_mode = false, mode_switch_works = true;
  std::vector<std::string> calls;  // "mode", "standby", "motion"
  std::vector<std::pair<double, double>> motions;
  bool connect(const std::string&) override { return true; }
  void enableCommandMode() override { calls.push_back("mode"); if (mode_switch_works) can_mode = true; }
  void requestStandby() override { calls.push_back("standby"); can_mode = false; }
  void sendMotion(double v, double w) override { calls.push_back("motion"); motions.push_back({v, w}); }
  BaseState state() override { return st; }
  int count(const std::string& c) const { int n = 0; for (const auto& x : calls) n += x == c; return n; }
};
double tk(int k) { return std::round(k * 0.02 * 1e6) / 1e6; }  // 50 Hz ticks
// A healthy base (standby, or CAN mode once enabled) whose reports keep arriving (t follows the clock).
void healthy(FakeBus& b, double t) { b.st.t = t; b.st.control_mode = b.can_mode ? 1 : 0; b.st.vehicle_state = 0; b.st.error_code = 0; b.st.battery_v = 25.0; }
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
                         Case{"no_state", [](BaseState& s) { s.t = -1; }, "arm_refused:no_base_state"},
                         Case{"vehicle_state", [](BaseState& s) { s.vehicle_state = 1; }, "arm_refused:base_fault"}}) {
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

TEST(TracerCore, ArmRefusedWhenBaseStateOld) {
  FakeBus b; TracerCore c(b, TracerParams{});
  healthy(b, 0.5);                               // the last report is 1.5 s old when arm arrives
  c.onArm(2.0, true);
  EXPECT_TRUE(b.calls.empty());
  EXPECT_EQ(c.tick(2.02).reason, "arm_refused:no_base_state");
}

TEST(TracerCore, BaseFaultWhileArmedDisarms) {
  for (int which = 0; which < 2; ++which) {
    FakeBus b; TracerCore c = armed(b);
    run(c, b, 1, 5);
    for (int k = 5; k < 40; ++k) {
      healthy(b, tk(k)); (which ? b.st.vehicle_state : b.st.error_code) = which ? 2 : 0x0100;
      c.onCmd(tk(k), 0.15, 0.0); c.tick(tk(k));
    }
    EXPECT_EQ(b.calls.back(), "standby") << which;
    for (size_t i = 4; i < b.motions.size(); ++i) EXPECT_DOUBLE_EQ(b.motions[i].first, 0.0) << which;
    EXPECT_EQ(c.tick(tk(40)).reason, "base_fault") << which;
  }
}

TEST(TracerCore, ShutdownDuringStoppingStillSendsStandby) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  c.onArm(tk(10), false); run(c, b, 10, 15);    // stopping: zeros, standby not sent yet
  ASSERT_EQ(b.count("standby"), 0);
  c.shutdown(tk(15));
  EXPECT_EQ(b.calls.back(), "standby");
  const size_t n = b.calls.size();
  run(c, b, 16, 60);
  EXPECT_EQ(b.calls.size(), n);                  // and nothing after
}

// Review I1: a CAN cable pulled while driving. Frames pile up in the adapter and go out when it is reconnected, so the
// node switches to zeros as soon as the base feedback (0x221, ~50 Hz) is older than link_fresh_s: the queue then ends
// in zeros. It stays armed until base_silent_s.
TEST(TracerCore, ArmedSendsZerosWhileBaseFeedbackStale) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);                              // feedback until t = 0.18
  for (int k = 10; k < 30; ++k) { c.onCmd(tk(k), 0.15, 0.1); c.tick(tk(k)); }  // feedback stuck at 0.18
  EXPECT_DOUBLE_EQ(b.motions[15].first, 0.15);   // tick 16, t = 0.32: 0.14 s old
  for (size_t i = 16; i < b.motions.size(); ++i) {  // ticks 17..29: older than 0.15 s
    EXPECT_DOUBLE_EQ(b.motions[i].first, 0.0) << i; EXPECT_DOUBLE_EQ(b.motions[i].second, 0.0) << i;
  }
  EXPECT_EQ(c.tick(tk(30)).mode, "armed");
  run(c, b, 31, 35);                             // feedback back within base_silent_s: commands again
  EXPECT_DOUBLE_EQ(b.motions.back().first, 0.15);
}

// Review I1: after a base_silent stop the standby frame was probably lost (nothing acknowledged it). When the base
// reports again and is still in CAN mode, send one standby; never more.
TEST(TracerCore, StandbyOnceWhenBaseReturnsInCanModeAfterSilence) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);                              // feedback until t = 0.18
  for (int k = 10; k < 150; ++k) c.tick(tk(k));  // silent: base_silent at 1.18 s, zeros, standby, disarmed
  ASSERT_EQ(c.tick(tk(150)).mode, "disarmed");
  const size_t n = b.calls.size();
  for (int k = 151; k < 200; ++k) { healthy(b, tk(k)); b.st.control_mode = 1; c.tick(tk(k)); }  // back, still CAN mode
  ASSERT_EQ(b.calls.size(), n + 1);
  EXPECT_EQ(b.calls.back(), "standby");
}

TEST(TracerCore, NoStandbyWhenBaseReturnsInStandby) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  for (int k = 10; k < 150; ++k) c.tick(tk(k));
  const size_t n = b.calls.size();
  for (int k = 151; k < 200; ++k) { healthy(b, tk(k)); b.st.control_mode = 0; c.tick(tk(k)); }
  EXPECT_EQ(b.calls.size(), n);
}

// Review I2: the command channel (nav_command) or the gate failed: dora reports it as InputClosed / NodeFailed.
TEST(TracerCore, UpstreamLostWhileArmedStops) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  const size_t m = b.motions.size();
  c.onUpstreamLost(tk(10));
  run(c, b, 10, 60);
  EXPECT_EQ(b.calls.back(), "standby");
  for (size_t i = m; i < b.motions.size(); ++i) EXPECT_DOUBLE_EQ(b.motions[i].first, 0.0);
  EXPECT_EQ(c.tick(tk(60)).reason, "upstream_lost");
  FakeBus b2; TracerCore c2(b2, TracerParams{});
  healthy(b2, 0.0); c2.onUpstreamLost(0.0); run(c2, b2, 0, 50);
  EXPECT_TRUE(b2.calls.empty());                 // nothing when not armed
}

// Review M6: armed, but the base never entered CAN mode (0x421#01 lost): stop with a reason after the grace period
// instead of claiming "armed" while the base ignores every command.
TEST(TracerCore, ArmedButBaseNotInCanModeStops) {
  FakeBus b; b.mode_switch_works = false; TracerCore c = armed(b);
  run(c, b, 1, 50);
  healthy(b, tk(50));
  EXPECT_EQ(c.tick(tk(50)).mode, "armed");      // 1.0 s: still inside the grace period
  run(c, b, 51, 100);
  EXPECT_EQ(b.calls.back(), "standby");
  EXPECT_EQ(c.tick(tk(100)).reason, "base_not_in_can_mode");
  FakeBus b2; TracerCore c2 = armed(b2);         // a base that did switch stays armed
  run(c2, b2, 1, 100);
  EXPECT_EQ(c2.tick(tk(100)).mode, "armed");
}

// Review M7: on Stop (or SIGTERM / SIGINT) the node holds zeros for stop_hold_s before standby, as on disarm.
TEST(TracerCore, ShutdownRequestHoldsZerosThenStandby) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  const size_t before = b.calls.size();
  c.requestShutdown(tk(10));
  for (int k = 10; k < 60; ++k) { healthy(b, tk(k)); c.tick(tk(k)); }
  std::vector<std::string> after(b.calls.begin() + static_cast<long>(before), b.calls.end());
  ASSERT_EQ(after.size(), 26u);                  // 25 zeros, then one standby
  EXPECT_EQ(after.back(), "standby");
  for (size_t i = b.motions.size() - 25; i < b.motions.size(); ++i) EXPECT_DOUBLE_EQ(b.motions[i].first, 0.0);
  EXPECT_EQ(c.tick(tk(60)).reason, "shutdown");
  FakeBus b2; TracerCore c2(b2, TracerParams{});
  c2.requestShutdown(0.0); run(c2, b2, 0, 30, false);
  EXPECT_TRUE(b2.calls.empty());
}

// Review M10: arm while still stopping is refused with a reason (it used to be dropped silently).
TEST(TracerCore, ArmWhileStoppingRefusedWithReason) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  c.onArm(tk(10), false); run(c, b, 10, 15);
  c.onArm(tk(15), true);
  healthy(b, tk(15));
  EXPECT_EQ(c.tick(tk(15)).reason, "arm_refused:stopping");
  EXPECT_EQ(b.count("mode"), 1);
}

// Review M11: no odometry from a base that has gone quiet (the last reported speed is not integrated on).
TEST(TracerCore, OdomHoldsWhileBaseSilent) {
  FakeBus b; TracerCore c(b, TracerParams{});
  for (int k = 0; k <= 25; ++k) { healthy(b, tk(k)); b.st.v = 0.2; c.tick(tk(k)); }  // x = 0.1 at t = 0.5
  for (int k = 26; k <= 75; ++k) c.tick(tk(k));  // feedback stuck at t = 0.5 with v = 0.2
  EXPECT_NEAR(c.tick(tk(76)).odom_x, 0.128, 1e-6);  // integrated only while <= 0.15 s old (ticks 26..32)
}

// --- estop input parsing (docs/CHASSIS_CONTRACT.md): a malformed message is an e-stop ------------------------------

TEST(EstopMessage, WellFormedValuesPassThrough) {
  bool ok = false;
  const std::string on = R"({"estop":true})", off = R"({"estop": false, "extra": 1})";
  EXPECT_TRUE(estopFromMessage(on.data(), on.size(), &ok)); EXPECT_TRUE(ok);
  EXPECT_FALSE(estopFromMessage(off.data(), off.size(), &ok)); EXPECT_TRUE(ok);
}

TEST(EstopMessage, MalformedCountsAsEstop) {
  for (const std::string m : {"", "{", "not json", "[]", "true", "{}", R"({"estop":"false"})", R"({"estop":0})",
                              R"({"estop":null})", R"({"stop":false})"}) {
    bool ok = true;
    EXPECT_TRUE(estopFromMessage(m.data(), m.size(), &ok)) << "message: " << m;
    EXPECT_FALSE(ok) << "message: " << m;
  }
  EXPECT_TRUE(estopFromMessage(nullptr, 0));
}

// --- state message (docs/CHASSIS_CONTRACT.md, output state): the optional, vehicle-neutral rc flag ------------------

TEST(StateMessage, RcFollowsControlMode3AndIsLeftOutWithoutAReport) {
  TracerCore::Tick k; k.mode = "disarmed"; k.reason = "boot";
  k.base.control_mode = -1;  // no report from the base yet: rc unknown
  auto j = stateMessage(k, 1.5);
  EXPECT_FALSE(j.contains("rc"));
  EXPECT_EQ(j.at("control_mode"), -1); EXPECT_EQ(j.at("reason"), "boot"); EXPECT_EQ(j.at("armed"), false);
  for (int cm : {0, 1, 2}) {  // standby, CAN, UART: no person on the remote
    k.base.control_mode = cm;
    j = stateMessage(k, 1.5);
    ASSERT_TRUE(j.at("rc").is_boolean()); EXPECT_FALSE(j.at("rc").get<bool>()) << cm;
  }
  k.base.control_mode = 3;
  j = stateMessage(k, 1.5);
  ASSERT_TRUE(j.at("rc").is_boolean()); EXPECT_TRUE(j.at("rc").get<bool>());
  EXPECT_EQ(j.at("control_mode"), 3);  // the raw code stays
}

// An RC takeover while armed: the state the node then sends says rc true and reason rc_override.
TEST(StateMessage, RcTakeoverWhileArmed) {
  FakeBus b; TracerCore c = armed(b);
  run(c, b, 1, 10);
  healthy(b, tk(10)); b.st.control_mode = 3;
  const auto j = stateMessage(c.tick(tk(10)), 0.0);
  EXPECT_EQ(j.at("reason"), "rc_override"); EXPECT_EQ(j.at("armed"), false); EXPECT_TRUE(j.at("rc").get<bool>());
}
