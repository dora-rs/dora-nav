// GateNodeCore: the Dora additions around GateLogic -- arm / disarm (design §4.5: zero while not armed), the e-stop
// also disarms, cancel as a message, and the status timeout when every input goes silent (M3 final review I4).
#include <cmath>
#include <string>

#include <gtest/gtest.h>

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
}
