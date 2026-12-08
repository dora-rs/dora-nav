// GateNodeCore: the Dora additions around GateLogic -- arm / disarm (design §4.5: zero while not armed), the e-stop
// also disarms, cancel as a message, and the status timeout when every input goes silent (M3 final review I4).
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "gate_node_core.h"

using namespace cmd_gate_dora;

namespace {
GateParams tracer() { GateParams p; p.max_vx = 0.2; p.max_wz = 0.6; return p; }
double r6(double x) { return std::round(x * 1e6) / 1e6; }
void expectZero(const GateNodeCore::Tick& k) { EXPECT_EQ(k.cmd.vx, 0.0); EXPECT_EQ(k.cmd.vy, 0.0); EXPECT_EQ(k.cmd.wz, 0.0); }
// Armed and tracking with status + cmd every 0.05 s from 0.0 to 1.0 (inclusive).
void armedUntil1s(GateNodeCore& c) {
  c.on_arm(0.0, true);
  for (int k = 0; k <= 20; ++k) { const double t = r6(k * 0.05); c.on_status(t, 0); c.on_cmd(t, 0.15, 0.1); c.tick(t); }
}
}  // namespace

TEST(GateNodeCore, StartsDisarmedZero) {
  GateNodeCore c(tracer()); c.on_status(0.0, 0); c.on_cmd(0.0, 0.3, 0.1);
  const auto k = c.tick(0.1);
  expectZero(k); EXPECT_EQ(k.reason, "disarmed"); EXPECT_FALSE(k.armed); EXPECT_FALSE(k.estop);
}

TEST(GateNodeCore, ArmPassesCmd) {
  GateNodeCore c(tracer()); c.on_arm(0.0, true); c.on_status(0.0, 0); c.on_cmd(0.0, 0.3, 0.1);
  const auto k = c.tick(0.1);
  EXPECT_DOUBLE_EQ(k.cmd.vx, 0.2); EXPECT_DOUBLE_EQ(k.cmd.wz, 0.1); EXPECT_EQ(k.reason, "ok"); EXPECT_TRUE(k.armed);
}

TEST(GateNodeCore, EstopDisarmsAndReleaseNeedsArm) {
  GateNodeCore c(tracer()); c.on_arm(0.0, true); c.on_status(0.0, 0); c.on_cmd(0.0, 0.1, 0.0);
  EXPECT_EQ(c.tick(0.05).reason, "ok");
  c.on_estop(0.1, true);
  auto k = c.tick(0.1);
  expectZero(k); EXPECT_EQ(k.reason, "estop"); EXPECT_TRUE(k.estop); EXPECT_FALSE(k.armed);
  c.on_estop(0.2, false); c.on_status(0.2, 0); c.on_cmd(0.2, 0.1, 0.0);
  k = c.tick(0.25);
  expectZero(k); EXPECT_EQ(k.reason, "disarmed"); EXPECT_FALSE(k.estop);
  c.on_arm(0.3, true);
  EXPECT_EQ(c.tick(0.3).reason, "ok");
}

TEST(GateNodeCore, ArmIgnoredWhileEstop) {
  GateNodeCore c(tracer()); c.on_status(0.0, 0); c.on_cmd(0.0, 0.1, 0.0);
  c.on_estop(0.0, true); c.on_arm(0.1, true);
  auto k = c.tick(0.1);
  EXPECT_EQ(k.reason, "estop"); EXPECT_FALSE(k.armed);
  c.on_estop(0.2, false);
  k = c.tick(0.2);
  EXPECT_EQ(k.reason, "disarmed"); EXPECT_FALSE(k.armed);
}

TEST(GateNodeCore, AllInputsSilentZeroWithin550ms) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  for (int k = 21; k <= 60; ++k) {  // only the timer from 1.05 to 3.0
    const double t = r6(k * 0.05);
    const auto o = c.tick(t);
    if (t >= 1.55 - 1e-9) { expectZero(o); EXPECT_NE(o.reason, "ok") << t; }
    if (std::fabs(t - 1.55) < 1e-9) EXPECT_EQ(o.reason, "stale_status");
  }
}

TEST(GateNodeCore, SilenceCancelsOnce) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  int n = 0; double at = -1;
  for (int k = 21; k <= 100; ++k) {
    const double t = r6(k * 0.05);
    if (c.tick(t).cancel) { ++n; at = t; }
  }
  EXPECT_EQ(n, 1); EXPECT_GE(at, 3.5); EXPECT_LE(at, 3.6);
  GateNodeCore c2(tracer()); armedUntil1s(c2);  // the same cancel carries the reason loc_lost
  std::string why;
  for (int k = 21; k <= 100; ++k) { const auto o = c2.tick(r6(k * 0.05)); if (o.cancel) why = o.cancel_reason; }
  EXPECT_EQ(why, "loc_lost");
}

// Plan 7 M5b: every armed -> disarmed transition cancels the goal once, with the reason (design 2026-11-22).
namespace {
// Ticks every 0.05 s over [t0, t1); returns the cancel reasons in order.
std::vector<std::string> cancels(GateNodeCore& c, double t0, double t1) {
  std::vector<std::string> out;
  for (double t = t0; t < t1 - 1e-9; t = r6(t + 0.05)) { const auto o = c.tick(t); if (o.cancel) out.push_back(o.cancel_reason); }
  return out;
}
}  // namespace

TEST(GateNodeCore, DisarmCancelsOnceWithReason) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_arm(1.02, false);
  auto k = c.tick(1.05);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "disarm"); EXPECT_FALSE(k.armed);
  EXPECT_FALSE(c.tick(1.1).cancel);
}

TEST(GateNodeCore, EstopCancelsOnceWithReason) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_estop(1.02, true);
  auto k = c.tick(1.05);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "estop");
  c.on_arm(1.07, false);                         // already disarmed: nothing more than the 0.2 s repeat
  EXPECT_EQ(cancels(c, 1.1, 1.5), std::vector<std::string>{"estop"});
}

TEST(GateNodeCore, NoCancelWhenAlreadyDisarmed) {
  GateNodeCore c(tracer()); c.on_status(0.0, 0);
  c.on_arm(0.0, false); c.on_estop(0.1, true); c.on_estop(0.2, false); c.on_arm(0.3, false);
  EXPECT_TRUE(cancels(c, 0.0, 1.0).empty());
}

TEST(GateNodeCore, ChassisDisarmAfterGraceDisarmsGate) {
  for (const std::string why : {"rc_override", "boot"}) {   // boot: the chassis node restarted (Review Focus 2)
    GateNodeCore c(tracer()); armedUntil1s(c);
    c.on_chassis(0.6, true, "armed");
    c.on_chassis(1.02, false, why);
    const auto k = c.tick(1.05);
    EXPECT_FALSE(k.armed) << why; EXPECT_EQ(k.reason, "disarmed") << why; expectZero(k);
    EXPECT_TRUE(k.cancel) << why; EXPECT_EQ(k.cancel_reason, "chassis:" + why);
    EXPECT_EQ(cancels(c, 1.1, 1.5), std::vector<std::string>{"chassis:" + why}) << why;  // the 0.2 s repeat only
  }
}

TEST(GateNodeCore, ChassisStateInsideGraceIgnored) {
  GateNodeCore c(tracer()); c.on_status(0.0, 0); c.on_cmd(0.0, 0.1, 0.0);
  c.on_arm(0.0, true);
  c.on_chassis(0.3, false, "boot");               // sent before the chassis saw the arm
  c.on_chassis(0.4, true, "armed"); c.on_chassis(0.8, true, "armed");
  c.on_status(0.8, 0); c.on_cmd(0.8, 0.1, 0.0);
  const auto k = c.tick(0.8);
  EXPECT_TRUE(k.armed); EXPECT_EQ(k.reason, "ok"); EXPECT_FALSE(k.cancel);
}

TEST(GateNodeCore, ChassisArmRefusedDisarmsAfterGrace) {
  GateNodeCore c(tracer()); c.on_status(0.0, 0);
  c.on_arm(0.0, true);
  c.on_chassis(0.2, false, "arm_refused:low_battery");
  EXPECT_TRUE(c.tick(0.25).armed);
  c.on_chassis(0.6, false, "arm_refused:low_battery");
  const auto k = c.tick(0.65);
  EXPECT_FALSE(k.armed); EXPECT_EQ(k.cancel_reason, "chassis:arm_refused:low_battery");
}

TEST(GateNodeCore, RearmRestartsGrace) {
  GateNodeCore c(tracer()); c.on_status(0.0, 0);
  c.on_arm(0.0, true); c.on_chassis(1.0, false, "rc_override");
  ASSERT_FALSE(c.tick(1.05).armed);
  c.on_arm(2.0, true);
  c.on_chassis(2.2, false, "rc_override");        // inside the new grace period
  EXPECT_TRUE(c.tick(2.25).armed);
  c.on_chassis(2.6, false, "rc_override");
  const auto k = c.tick(2.65);
  EXPECT_FALSE(k.armed); EXPECT_EQ(k.cancel_reason, "chassis:rc_override");
}

TEST(GateNodeCore, ArmDuringEstopNoExtraCancel) {   // Review Focus 3
  GateNodeCore c(tracer()); c.on_status(0.0, 0);
  c.on_estop(0.0, true); c.on_arm(0.1, true); c.on_chassis(1.0, false, "arm_refused:estop");
  EXPECT_TRUE(cancels(c, 0.0, 2.0).empty());
}

TEST(GateNodeCore, LocLostAndDisarmSameTickMerged) {   // Review Focus 4: merged, reason disarm (+ its 0.2 s repeat)
  GateNodeCore probe(tracer()); armedUntil1s(probe);
  double at = -1;
  for (int k = 21; k <= 100 && at < 0; ++k) { const double t = r6(k * 0.05); if (probe.tick(t).cancel) at = t; }
  ASSERT_GT(at, 0);
  GateNodeCore c(tracer()); armedUntil1s(c);
  std::vector<std::string> got;
  for (int k = 21; k <= 100; ++k) {
    const double t = r6(k * 0.05);
    if (std::fabs(t - at) < 1e-9) c.on_arm(t, false);
    const auto o = c.tick(t);
    if (o.cancel) got.push_back(o.cancel_reason);
  }
  EXPECT_EQ(got, (std::vector<std::string>{"disarm", "disarm"}));
}

// M5b final review I1: a goal_resume resend already in flight when the disarm cancel goes out would become ACTIVE
// behind it (and drive on after a re-arm). The cancel is repeated once 0.2 s later while still disarmed.
TEST(GateNodeCore, DisarmCancelRepeatedOnceAfter200ms) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_arm(1.02, false);
  std::vector<std::pair<double, std::string>> got;
  for (int k = 21; k <= 60; ++k) { const double t = r6(k * 0.05); const auto o = c.tick(t); if (o.cancel) got.push_back({t, o.cancel_reason}); }
  ASSERT_EQ(got.size(), 2u);
  EXPECT_DOUBLE_EQ(got[0].first, 1.05); EXPECT_EQ(got[0].second, "disarm");
  EXPECT_DOUBLE_EQ(got[1].first, 1.25); EXPECT_EQ(got[1].second, "disarm");
}

TEST(GateNodeCore, NoRepeatAfterRearm) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_arm(1.02, false);
  ASSERT_TRUE(c.tick(1.05).cancel);
  c.on_arm(1.1, true);                             // re-armed before the repeat is due
  EXPECT_TRUE(cancels(c, 1.1, 3.0).empty());
}

// The start-up line of a robot without min_vx (the Tracer: max_vx 0.2, max_wz 0.6) is exactly the line before the
// Ackermann reverse floor existed (991be80); min_vx appears only when it is set.
TEST(GateNodeCore, StartupLineShowsMinVxOnlyWhenSet) {
  EXPECT_EQ(startupLine("gen/cmd_gate.json", tracer()),
            "[cmd_gate_dora] gen/cmd_gate.json: stale_cmd 0.5 s, stale_status 0.5 s, cancel_after 2 s, max_vx "
            "0.200000, max_wz 0.600000; starts DISARMED");
  GateParams ack; ack.max_vx = 0.3; ack.min_vx = -0.2; ack.max_wz = 0.158;
  EXPECT_EQ(startupLine("gen/cmd_gate.json", ack),
            "[cmd_gate_dora] gen/cmd_gate.json: stale_cmd 0.5 s, stale_status 0.5 s, cancel_after 2 s, max_vx "
            "0.300000, min_vx -0.200000, max_wz 0.158000; starts DISARMED");
}

TEST(GateNodeCore, StartupLineShowsMaxVyOnlyWhenSet) {   // W7: max_vy 0 (vy forced to 0) logs as before
  GateParams p = tracer(); p.max_vy = 0.1;
  EXPECT_EQ(startupLine("gen/cmd_gate.json", p),
            "[cmd_gate_dora] gen/cmd_gate.json: stale_cmd 0.5 s, stale_status 0.5 s, cancel_after 2 s, max_vx "
            "0.200000, max_wz 0.600000, max_vy 0.100000; starts DISARMED");
}

// Navigation interface v1 (docs/NAV_API.md): a user's cancel request ends the goal once, the gate stays armed.
TEST(GateNodeCore, UserCancelWhileArmedCancelsOnceAndStaysArmed) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_cancel_request(1.02);
  auto k = c.tick(1.05);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "user"); EXPECT_TRUE(k.armed); EXPECT_EQ(k.reason, "ok");
  c.on_status(1.25, 0); c.on_cmd(1.25, 0.15, 0.1);
  k = c.tick(1.3);                       // no repeat: the gate is armed
  EXPECT_FALSE(k.cancel); EXPECT_TRUE(k.armed); EXPECT_DOUBLE_EQ(k.cmd.vx, 0.15);
}

TEST(GateNodeCore, UserCancelWhileDisarmedDoesNothing) {
  GateNodeCore c(tracer()); c.on_status(0.0, 0);
  c.on_cancel_request(0.1);
  const auto k = c.tick(0.15);
  EXPECT_FALSE(k.cancel); EXPECT_FALSE(k.armed);
}

TEST(GateNodeCore, DisarmInTheSameTickWinsOverUserCancel) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_arm(1.02, false); c.on_cancel_request(1.03);
  const auto k = c.tick(1.05);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "disarm"); EXPECT_FALSE(k.armed);
}

// W7: the node passes the command's vy to the gate, which caps it with max_vy (default 0: forced to 0)
TEST(GateNodeCore, VyCappedByMaxVy) {
  GateNodeCore c(tracer()); c.on_arm(0.0, true); c.on_status(0.0, 0); c.on_cmd(0.0, 0.1, 0.3, 0.1);
  EXPECT_DOUBLE_EQ(c.tick(0.05).cmd.vy, 0.0);
  GateParams p = tracer(); p.max_vy = 0.2;
  GateNodeCore d(p); d.on_arm(0.0, true); d.on_status(0.0, 0); d.on_cmd(0.0, 0.1, 0.3, 0.1);
  EXPECT_DOUBLE_EQ(d.tick(0.05).cmd.vy, 0.2);
}

// Review 2026-11-29 (Codex): a user's cancel names its goal; the gate passes the goal_id on (the controller, the
// planners and goal_resume check it), one request per tick in order, so cancel(A) cannot end a goal B sent meanwhile.
TEST(GateNodeCore, UserCancelCarriesItsGoalId) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_cancel_request(1.02, "A");
  auto k = c.tick(1.05);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "user"); EXPECT_EQ(k.cancel_goal_id, "A"); EXPECT_TRUE(k.armed);
  c.on_cancel_request(1.06);             // no goal_id: whatever goal is active
  k = c.tick(1.1);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "user"); EXPECT_EQ(k.cancel_goal_id, "");
  k = c.tick(1.15);
  EXPECT_FALSE(k.cancel);
}

TEST(GateNodeCore, TwoUserCancelsInOneTickGoOutOneByOne) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_cancel_request(1.02, "A"); c.on_cancel_request(1.03, "B");
  auto k = c.tick(1.05);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_goal_id, "A");
  k = c.tick(1.1);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "user"); EXPECT_EQ(k.cancel_goal_id, "B");
  EXPECT_FALSE(c.tick(1.15).cancel);
  for (int i = 0; i < 20; ++i) c.on_cancel_request(1.2, "g" + std::to_string(i));   // bounded
  int n = 0;
  for (int i = 0; i < 30; ++i) n += c.tick(r6(1.25 + i * 0.05)).cancel ? 1 : 0;
  EXPECT_EQ(n, 8);
}

TEST(GateNodeCore, DisarmDropsQueuedUserCancels) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  c.on_cancel_request(1.02, "A"); c.on_cancel_request(1.02, "B"); c.on_arm(1.03, false);
  auto k = c.tick(1.05);
  EXPECT_TRUE(k.cancel); EXPECT_EQ(k.cancel_reason, "disarm"); EXPECT_EQ(k.cancel_goal_id, "");
  EXPECT_FALSE(c.tick(1.1).cancel); EXPECT_FALSE(c.tick(1.15).cancel);
}

TEST(GateNodeCore, ExecutionCancelPreservesFullContext) {
  GateNodeCore c(tracer()); armedUntil1s(c);
  nlohmann::json e={{"robot_id","r1"},{"resource","base"},{"task_id","task-A"},{"backend_goal_id","A"},
    {"backend_instance","nav-instance"},{"control_epoch","2"},{"boot_id","boot-A"},{"hard_deadline_ns","1000000000"},
    {"limits",{{"linear_speed_m_s",0.2},{"angular_speed_rad_s",0.3}}}};
  c.on_cancel_request(1.02,"A",e);
  auto k=c.tick(1.05); ASSERT_TRUE(k.cancel);
  EXPECT_EQ(k.cancel_goal_id,"A"); EXPECT_EQ(k.cancel_execution,e);
}
