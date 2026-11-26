// Go2Core with a fake SportLink that records every request: no Move until armed (only the boot StopMove and the resend
// after base_silent while disarmed), the arm preflight, 50 Hz Move with caps (reverse stays reverse, never a lateral
// speed), StopMove every tick while armed without a fresh command or fresh reports, and StopMove on every way out
// (stop_hold_s on disarm, e-stop, a non-walkable state, silent reports, a lost upstream, shutdown; rc_stop_ticks on a
// remote takeover).
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "go2_core.h"
#include "estop_message.h"

using namespace go2_twist;

namespace {
struct Req {
  int64_t api;
  double x, y, z;
};
struct FakeLink : SportLink {
  Feedback fb;
  bool reporting = true;            // the robot's state reports keep arriving
  std::vector<Req> sent;
  void sendMove(double vx, double vy, double wz) override { sent.push_back({kApiMove, vx, vy, wz}); }
  void sendStopMove() override { sent.push_back({kApiStopMove, 0, 0, 0}); }
  Feedback feedback() override { return fb; }
  int count(int64_t api) const { int n = 0; for (const auto& r : sent) n += r.api == api; return n; }
  int64_t last() const { return sent.empty() ? 0 : sent.back().api; }
};

Go2Params params() {   // the values of config/go2_twist_default.json, caps of robots/go2_mid360
  Go2Params p;
  p.cmd_timeout_s = 0.4; p.stop_hold_s = 0.5; p.max_v = 0.2; p.max_w = 0.4;
  p.link_fresh_s = 0.3; p.base_silent_s = 0.6; p.min_battery_soc = 20;
  p.rc_deadzone = 0.05; p.rc_hold_s = 0.5; p.rc_stop_ticks = 3; p.walk_modes = {0}; p.walk_error_codes = {100};
  return p;
}
double tk(int k) { return std::round(k * 0.02 * 1e6) / 1e6; }  // 50 Hz ticks
// A standing Go2 ready to walk whose reports arrive now (unless reporting is off).
void healthy(FakeLink& l, double t) {
  if (!l.reporting) return;
  l.fb.sport_t = t; l.fb.low_t = t; l.fb.mode = 0; l.fb.error_code = 100; l.fb.soc = 60;
}
// Someone pushes a stick (a /wirelesscontroller frame now) / lets it go (an all-zero frame now).
void stick(FakeLink& l, double t) { l.fb.rc_t = t; l.fb.rc_sticks[1] = 0.6; l.fb.rc_keys = 0; }
void release(FakeLink& l, double t) { l.fb.rc_t = t; l.fb.rc_sticks[1] = 0.0; l.fb.rc_keys = 0; }
// Tick k0..k1-1 and (optionally) a fresh command (0.15, 0.1) every tick.
void run(Go2Core& c, FakeLink& l, int k0, int k1, bool cmd = true, double v = 0.15, double w = 0.1) {
  for (int k = k0; k < k1; ++k) { healthy(l, tk(k)); if (cmd) c.onCmd(tk(k), v, w); c.tick(tk(k)); }
}
Go2Core armed(FakeLink& l) {
  Go2Core c(l, params());
  healthy(l, 0.0); c.tick(0.0);
  c.onArm(0.0, true);
  EXPECT_TRUE(c.tick(0.0).armed);
  l.sent.clear();
  return c;
}
// After a stop at tick k0: StopMove every tick for stop_hold_s (25 ticks), then nothing, and disarmed.
void expectStopSequence(Go2Core& c, FakeLink& l, int k0, const std::string& reason, bool cmd = true) {
  l.sent.clear();
  for (int k = k0; k < k0 + 25; ++k) {
    healthy(l, tk(k)); if (cmd) c.onCmd(tk(k), 0.15, 0.1);
    const auto t = c.tick(tk(k));
    EXPECT_FALSE(t.armed); EXPECT_EQ(t.reason, reason); EXPECT_EQ(t.sent, "stop_move") << "tick " << k;
  }
  EXPECT_EQ(l.count(kApiStopMove), 25); EXPECT_EQ(l.count(kApiMove), 0);
  run(c, l, k0 + 25, k0 + 100, cmd);
  EXPECT_EQ(l.count(kApiStopMove), 25) << "nothing after the hold";
  EXPECT_EQ(l.count(kApiMove), 0);
  const auto t = c.tick(tk(k0 + 100));
  EXPECT_EQ(t.mode, "disarmed"); EXPECT_EQ(t.reason, reason); EXPECT_FALSE(t.armed);
}
}  // namespace

TEST(Go2Core, UnarmedSendsNoMoveOnlyTheBootStopMove) {
  FakeLink l; Go2Core c(l, params());
  run(c, l, 0, 200);
  EXPECT_EQ(l.count(kApiMove), 0);
  EXPECT_EQ(l.count(kApiStopMove), 25);
  const auto t = c.tick(tk(200));
  EXPECT_EQ(t.mode, "disarmed"); EXPECT_EQ(t.reason, "boot"); EXPECT_FALSE(t.armed);
}

TEST(Go2Core, BootStopMoveOnceFromFirstFreshWalkableTickStateStaysDisarmed) {
  FakeLink l; Go2Core c(l, params());
  for (int k = 0; k < 10; ++k) EXPECT_EQ(c.tick(tk(k)).sent, "");     // no report yet: nothing
  for (int k = 10; k < 35; ++k) {                                       // first fresh report at tick 10
    healthy(l, tk(k)); c.onCmd(tk(k), 0.15, 0.1);
    const auto t = c.tick(tk(k));
    EXPECT_EQ(t.sent, "stop_move") << k; EXPECT_FALSE(t.armed); EXPECT_EQ(t.reason, "boot"); EXPECT_EQ(t.mode, "disarmed");
  }
  EXPECT_EQ(l.count(kApiStopMove), 25); EXPECT_EQ(l.count(kApiMove), 0);
  run(c, l, 35, 100);
  EXPECT_EQ(l.count(kApiStopMove), 25) << "stop_hold_s, then silence";
  l.reporting = false; run(c, l, 100, 200);                             // reports lost and back: once per process
  l.reporting = true; run(c, l, 200, 300);
  EXPECT_EQ(l.count(kApiStopMove), 25);
}

TEST(Go2Core, BootStopMoveWaitsForAWalkableState) {
  FakeLink l; Go2Core c(l, params());
  for (int k = 0; k < 50; ++k) { healthy(l, tk(k)); l.fb.error_code = 1001; c.tick(tk(k)); }   // lying: cannot walk
  EXPECT_TRUE(l.sent.empty());
  run(c, l, 50, 150);                                                   // up, 100 at tick 50
  EXPECT_EQ(l.count(kApiStopMove), 25); EXPECT_EQ(l.count(kApiMove), 0);
}

TEST(Go2Core, BootStopMoveWaitsForAnIdleRemoteAndSkipsRemoteTicks) {
  FakeLink l; Go2Core c(l, params());
  for (int k = 0; k < 20; ++k) { healthy(l, tk(k)); stick(l, tk(k)); EXPECT_EQ(c.tick(tk(k)).sent, ""); }
  for (int k = 20; k < 100; ++k) {                                      // let go at 20, again on the stick 25..29
    healthy(l, tk(k));
    if (k >= 25 && k < 30) stick(l, tk(k));
    else if (k == 20 || k == 30) release(l, tk(k));
    const auto t = c.tick(tk(k));
    EXPECT_EQ(t.sent, (k >= 20 && k < 45 && !(k >= 25 && k < 30)) ? "stop_move" : "") << k;
  }
  EXPECT_EQ(l.count(kApiStopMove), 20); EXPECT_EQ(l.count(kApiMove), 0);
}

TEST(Go2Core, BootStopMoveSkippedWhenArmedFirst) {
  {  // armed before the first tick: the armed sending takes over, no boot series ever
    FakeLink l; Go2Core c(l, params());
    healthy(l, 0.0); c.onArm(0.0, true);
    run(c, l, 0, 10);
    EXPECT_EQ(l.count(kApiMove), 10); EXPECT_EQ(l.count(kApiStopMove), 0);
    c.onArm(tk(10), false);
    expectStopSequence(c, l, 10, "disarm");                             // 25 StopMoves, then nothing
  }
  {  // armed during the boot series: it stops, and does not come back after a disarm
    FakeLink l; Go2Core c(l, params());
    run(c, l, 0, 5);
    EXPECT_EQ(l.count(kApiStopMove), 5);
    c.onArm(tk(5), true);
    l.sent.clear(); run(c, l, 5, 10);
    EXPECT_EQ(l.count(kApiMove), 5); EXPECT_EQ(l.count(kApiStopMove), 0);
    c.onArm(tk(10), false);
    expectStopSequence(c, l, 10, "disarm");
  }
}

TEST(Go2Core, ArmedStreamsMoveWithoutLateralSpeed) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 51);
  ASSERT_EQ(l.count(kApiMove), 50);
  EXPECT_DOUBLE_EQ(l.sent.back().x, 0.15); EXPECT_DOUBLE_EQ(l.sent.back().z, 0.1);
  for (const auto& r : l.sent) EXPECT_EQ(r.y, 0.0);
  EXPECT_EQ(c.tick(tk(51)).reason, "armed");
}

TEST(Go2Core, CapsBothWaysAndReverseNeverForward) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 5, true, 1.0, 2.0);
  EXPECT_DOUBLE_EQ(l.sent.back().x, 0.2); EXPECT_DOUBLE_EQ(l.sent.back().z, 0.4);
  run(c, l, 5, 10, true, -1.0, -2.0);
  EXPECT_DOUBLE_EQ(l.sent.back().x, -0.2); EXPECT_DOUBLE_EQ(l.sent.back().z, -0.4);
  run(c, l, 10, 15, true, -0.05, 0.0);
  EXPECT_DOUBLE_EQ(l.sent.back().x, -0.05);
  for (const auto& r : l.sent) EXPECT_EQ(r.y, 0.0);
}

TEST(Go2Core, NonFiniteCommandIsZero) {
  FakeLink l; Go2Core c = armed(l);
  healthy(l, tk(1)); c.onCmd(tk(1), std::nan(""), 0.1); c.tick(tk(1));
  ASSERT_EQ(l.count(kApiMove), 1);
  EXPECT_EQ(l.sent.back().x, 0.0); EXPECT_EQ(l.sent.back().z, 0.0);
}

TEST(Go2Core, ZeroCommandIsMoveZero) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 5, true, 0.0, 0.0);
  EXPECT_EQ(l.count(kApiMove), 4); EXPECT_EQ(l.sent.back().x, 0.0); EXPECT_EQ(l.sent.back().z, 0.0);
}

TEST(Go2Core, CommandTimeoutStopMoveEveryTickWhileArmedThenResumes) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);                        // last command at tick 9 (0.18 s)
  l.sent.clear();
  run(c, l, 10, 29, false);                // up to 0.56 s: 0.38 s old, still fresh
  EXPECT_EQ(l.count(kApiMove), 19); EXPECT_EQ(l.count(kApiStopMove), 0);
  l.sent.clear();
  run(c, l, 29, 100, false);               // 0.58 s: 0.40 s old -> stale from tick 30
  EXPECT_EQ(l.count(kApiMove), 1);         // tick 29 (exactly 0.40 s)
  EXPECT_EQ(l.count(kApiStopMove), 70);    // every tick 30..99 (contract rule 2), not just stop_hold_s
  const auto t = c.tick(tk(100));
  EXPECT_TRUE(t.armed); EXPECT_EQ(t.sent, "stop_move");   // a timeout does not disarm
  l.sent.clear();
  run(c, l, 101, 105);
  EXPECT_EQ(l.count(kApiMove), 4);
}

TEST(Go2Core, DisarmStopMove) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);
  c.onArm(tk(10), false);
  expectStopSequence(c, l, 10, "disarm");
}

TEST(Go2Core, EstopStopsBlocksArmAndNeedsExplicitArm) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);
  c.onEstop(tk(10), true);
  expectStopSequence(c, l, 10, "estop");
  c.onArm(tk(120), true);
  EXPECT_EQ(c.tick(tk(120)).reason, "arm_refused:estop");
  l.sent.clear(); run(c, l, 121, 140);
  EXPECT_TRUE(l.sent.empty());
  c.onEstop(tk(140), false);
  run(c, l, 140, 160);
  EXPECT_TRUE(l.sent.empty()) << "a release is no arm";
  EXPECT_FALSE(c.tick(tk(160)).armed);
  c.onArm(tk(161), true);
  run(c, l, 161, 163);
  EXPECT_EQ(l.count(kApiMove), 2);
}

TEST(Go2Core, EstopWhileDisarmedHoldsArm) {
  FakeLink l; Go2Core c(l, params());
  run(c, l, 0, 5);
  c.onEstop(tk(5), true);
  c.onArm(tk(6), true);
  EXPECT_EQ(c.tick(tk(6)).reason, "arm_refused:estop");
  run(c, l, 7, 50);
  EXPECT_EQ(l.count(kApiMove), 0);
}

TEST(Go2Core, ArmRefusals) {
  {  // no report yet
    FakeLink l; Go2Core c(l, params());
    c.onArm(0.0, true);
    EXPECT_EQ(c.tick(0.0).reason, "arm_refused:no_feedback");
  }
  {  // reports older than link_fresh_s
    FakeLink l; Go2Core c(l, params());
    healthy(l, 0.0); c.onArm(0.31, true);
    EXPECT_EQ(c.tick(0.31).reason, "arm_refused:no_feedback");
  }
  {  // someone operates the remote
    FakeLink l; Go2Core c(l, params());
    healthy(l, 1.0); l.fb.rc_t = 0.9; l.fb.rc_sticks[1] = 0.4;
    c.onArm(1.0, true);
    EXPECT_EQ(c.tick(1.0).reason, "arm_refused:rc_active");
  }
  {  // a key held
    FakeLink l; Go2Core c(l, params());
    healthy(l, 1.0); l.fb.rc_t = 0.9; l.fb.rc_keys = 256;
    c.onArm(1.0, true);
    EXPECT_EQ(c.tick(1.0).reason, "arm_refused:rc_active");
  }
  for (uint32_t code : {1001u, 1002u, 2006u, 0u}) {  // lying, locked standing, lying down, unknown
    FakeLink l; Go2Core c(l, params());
    healthy(l, 1.0); l.fb.error_code = code;
    c.onArm(1.0, true);
    EXPECT_EQ(c.tick(1.0).reason, "arm_refused:not_walkable") << code;
  }
  {  // a mode never observed
    FakeLink l; Go2Core c(l, params());
    healthy(l, 1.0); l.fb.mode = 3;
    c.onArm(1.0, true);
    EXPECT_EQ(c.tick(1.0).reason, "arm_refused:not_walkable");
  }
  {  // no battery report
    FakeLink l; Go2Core c(l, params());
    healthy(l, 1.0); l.fb.low_t = -1;
    c.onArm(1.0, true);
    EXPECT_EQ(c.tick(1.0).reason, "arm_refused:no_battery_state");
  }
  {  // low battery
    FakeLink l; Go2Core c(l, params());
    healthy(l, 1.0); l.fb.soc = 19;
    c.onArm(1.0, true);
    const auto t = c.tick(1.0);
    EXPECT_EQ(t.reason, "arm_refused:low_battery"); EXPECT_FALSE(t.armed);
    EXPECT_EQ(l.count(kApiMove), 0);                // (the boot StopMove is all it sends)
  }
}

TEST(Go2Core, RemoteReleaseFramesAreNotInUse) {
  FakeLink l; Go2Core c(l, params());
  healthy(l, 1.0); l.fb.rc_t = 0.99;           // the all-zero frame the remote sends on release
  c.onArm(1.0, true);
  EXPECT_TRUE(c.tick(1.0).armed);
}

TEST(Go2Core, RemoteTakeoverOnlyAShortStopMoveSeries) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);
  l.sent.clear();
  for (int k = 10; k < 100; ++k) {
    healthy(l, tk(k)); stick(l, tk(k)); c.onCmd(tk(k), 0.15, 0.1);   // the operator keeps the stick pushed
    const auto t = c.tick(tk(k));
    EXPECT_FALSE(t.armed); EXPECT_EQ(t.reason, "rc_override");
    EXPECT_EQ(t.sent, k < 13 ? "stop_move" : "") << k;               // rc_stop_ticks 3, then leave the robot to him
  }
  EXPECT_EQ(l.count(kApiStopMove), 3); EXPECT_EQ(l.count(kApiMove), 0);
  EXPECT_EQ(c.tick(tk(100)).mode, "disarmed");
  release(l, tk(100)); run(c, l, 100, 200);
  EXPECT_EQ(l.count(kApiStopMove), 3) << "nothing when he lets go either";
  c.onArm(tk(200), true);
  EXPECT_TRUE(c.tick(tk(200)).armed);
}

TEST(Go2Core, ResendAfterBaseSilentWaitsForAnIdleRemote) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);
  l.reporting = false; run(c, l, 10, 100);                       // base_silent, 25 StopMoves, disarmed
  EXPECT_EQ(c.tick(tk(100)).reason, "base_silent");
  l.reporting = true; l.sent.clear();
  for (int k = 100; k < 150; ++k) { healthy(l, tk(k)); stick(l, tk(k)); c.tick(tk(k)); }   // back, remote in use
  EXPECT_TRUE(l.sent.empty());
  release(l, tk(150));
  run(c, l, 150, 250);
  EXPECT_EQ(l.count(kApiStopMove), 25); EXPECT_EQ(l.count(kApiMove), 0);
}

TEST(Go2Core, NotWalkableStopsAsBaseFault) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);
  l.sent.clear();
  for (int k = 10; k < 35; ++k) {
    healthy(l, tk(k)); l.fb.error_code = 1002; c.onCmd(tk(k), 0.15, 0.1);
    const auto t = c.tick(tk(k));
    EXPECT_FALSE(t.armed); EXPECT_EQ(t.reason, "base_fault"); EXPECT_EQ(t.sent, "stop_move");
  }
  EXPECT_EQ(l.count(kApiMove), 0);
  // back to 100: still disarmed until an explicit arm
  run(c, l, 35, 100);
  EXPECT_EQ(l.count(kApiMove), 0); EXPECT_EQ(c.tick(tk(100)).reason, "base_fault");
}

TEST(Go2Core, StaleReportsStopMoveThenBaseSilentThenResendOnReturn) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);                            // last report at tick 9 (0.18 s)
  l.reporting = false; l.sent.clear();
  run(c, l, 10, 25);                           // up to 0.48 s: 0.30 s old at tick 24
  EXPECT_EQ(l.count(kApiMove), 15);
  run(c, l, 25, 40);                           // stale: StopMove every tick while still armed
  EXPECT_EQ(l.count(kApiMove), 15); EXPECT_EQ(l.count(kApiStopMove), 15);
  EXPECT_TRUE(c.tick(tk(39)).armed);
  l.sent.clear();
  auto t = c.tick(tk(40));                     // 0.62 s old > base_silent_s
  EXPECT_FALSE(t.armed); EXPECT_EQ(t.reason, "base_silent"); EXPECT_EQ(t.sent, "stop_move");
  run(c, l, 41, 100);
  EXPECT_EQ(l.count(kApiMove), 0); EXPECT_EQ(l.count(kApiStopMove), 25);
  l.reporting = true; l.sent.clear();
  run(c, l, 100, 200);                         // back: StopMove again for stop_hold_s, still disarmed
  EXPECT_EQ(l.count(kApiStopMove), 25); EXPECT_EQ(l.count(kApiMove), 0);
  t = c.tick(tk(200));
  EXPECT_FALSE(t.armed); EXPECT_EQ(t.reason, "base_silent");
  c.onArm(tk(201), true);
  EXPECT_TRUE(c.tick(tk(201)).armed);
}

TEST(Go2Core, UpstreamLostStops) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);
  c.onUpstreamLost(tk(10));
  expectStopSequence(c, l, 10, "upstream_lost");
}

TEST(Go2Core, ShutdownStopsAndLastResortSendsStopMove) {
  {
    FakeLink l; Go2Core c = armed(l);
    run(c, l, 1, 10);
    c.requestShutdown(tk(10));
    expectStopSequence(c, l, 10, "shutdown", false);
    l.sent.clear(); c.shutdown(tk(200));
    EXPECT_TRUE(l.sent.empty()) << "disarmed: nothing more";
  }
  {
    FakeLink l; Go2Core c = armed(l);
    run(c, l, 1, 10);
    l.sent.clear(); c.shutdown(tk(10));       // no ticks left
    EXPECT_EQ(l.count(kApiStopMove), 3); EXPECT_EQ(l.last(), kApiStopMove);
    EXPECT_EQ(c.tick(tk(11)).mode, "disarmed");
  }
}

TEST(Go2Core, ArmWhileStoppingRefusedThenExplicitArmWorks) {
  FakeLink l; Go2Core c = armed(l);
  run(c, l, 1, 10);
  c.onArm(tk(10), false);
  c.tick(tk(10));
  c.onArm(tk(11), true);
  EXPECT_EQ(c.tick(tk(11)).reason, "arm_refused:stopping");
  run(c, l, 12, 60);
  l.sent.clear();
  c.onArm(tk(60), true);
  run(c, l, 60, 62);
  EXPECT_EQ(l.count(kApiMove), 2);
}

TEST(Go2Core, EveryStopReasonIsDistinct) {
  // C7 tells the chassis-side events apart by reason: base_silent, rc_override, base_fault
  FakeLink a, b, d;
  Go2Core ca = armed(a), cb = armed(b), cd = armed(d);
  a.reporting = false;
  run(ca, a, 1, 40);
  b.fb.rc_t = tk(1); b.fb.rc_keys = 4; run(cb, b, 1, 3);
  healthy(d, tk(1)); d.fb.error_code = 1001; cd.tick(tk(1));
  EXPECT_EQ(ca.tick(tk(40)).reason, "base_silent");
  EXPECT_EQ(cb.tick(tk(3)).reason, "rc_override");
  EXPECT_EQ(cd.tick(tk(1)).reason, "base_fault");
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
