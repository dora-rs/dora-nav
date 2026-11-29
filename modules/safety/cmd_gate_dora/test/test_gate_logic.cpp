// GateLogic: superlio_nav/test/test_gate.py ported one to one (same numbers; names in CamelCase).
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "gate_logic.h"

using namespace cmd_gate_dora;

namespace {
void expectTwist(const Twist& v, double vx, double vy, double wz) {
  EXPECT_DOUBLE_EQ(v.vx, vx); EXPECT_DOUBLE_EQ(v.vy, vy); EXPECT_DOUBLE_EQ(v.wz, wz);
}
void expectZero(const std::pair<Twist, std::string>& o, const char* reason) {
  expectTwist(o.first, 0, 0, 0); EXPECT_EQ(o.second, reason);
}
GateParams cancelAfter(double s) { GateParams p; p.cancel_after_s = s; return p; }

constexpr double DT = 0.05;  // cmd_gate's tick
double r6(double x) { return std::round(x * 1e6) / 1e6; }
std::vector<double> ticks(double t0, double t1) {
  const int n = static_cast<int>(std::lround((t1 - t0) / DT));
  std::vector<double> v;
  for (int k = 0; k <= n; ++k) v.push_back(r6(t0 + k * DT));
  return v;
}
struct Drive { std::vector<double> fired; std::set<std::string> reasons; };
// Tick the gate from t0 to t1 inclusive; publish status `code` every `status_every` s (<= 0: none in this window).
Drive drive(GateLogic& g, double t0, double t1, double status_every = -1, int code = 0, bool ready = true) {
  Drive d; double next_status = t0;
  for (double t : ticks(t0, t1)) {
    if (status_every > 0 && t + 1e-9 >= next_status) { g.on_status(t, code); next_status = t + status_every; }
    g.on_cmd(t, 0.3, 0.0, 0.0);
    d.reasons.insert(g.output(t).second);
    if (g.take_cancel_request(t, ready)) d.fired.push_back(t);
  }
  return d;
}
}  // namespace

TEST(GateLogic, NoStatusYetIsZero) {
  GateLogic g; g.on_cmd(0.0, 0.3, 0.0, 0.1);
  expectZero(g.output(0.1), "no_status");
}

TEST(GateLogic, NoCmdYetIsZero) {
  GateLogic g; g.on_status(0.0, 0);
  expectZero(g.output(0.1), "no_cmd");
}

TEST(GateLogic, PassesFreshCmdWhenLocalized) {
  GateLogic g; g.on_status(0.0, 0); g.on_cmd(0.0, 0.3, 0.0, 0.1);
  const auto o = g.output(0.2);
  expectTwist(o.first, 0.3, 0.0, 0.1); EXPECT_EQ(o.second, "ok");
}

TEST(GateLogic, StaleCmdIsZero) {
  GateLogic g; g.on_status(0.9, 0); g.on_cmd(0.0, 0.3, 0.0, 0.1);
  expectZero(g.output(0.6), "stale_cmd");
}

TEST(GateLogic, NotNormalAndStaleStatusAreZero) {
  GateLogic g; g.on_cmd(1.0, 0.3, 0.0, 0.0);
  g.on_status(1.0, 2);
  expectZero(g.output(1.1), "not_localized");
  g.on_status(1.0, 0); g.on_cmd(1.6, 0.3, 0.0, 0.0);
  expectZero(g.output(1.6), "stale_status");
}

TEST(GateLogic, EstopWinsUntilReleased) {
  GateLogic g; g.on_status(0.0, 0); g.on_cmd(0.0, 0.3, 0.0, 0.0);
  g.on_estop(true);
  expectZero(g.output(0.1), "estop");
  g.on_estop(false);
  EXPECT_EQ(g.output(0.1).second, "ok");
}

TEST(GateLogic, LocLostEdgeFiresOnce) {
  GateLogic g; g.on_status(0.0, 0);
  EXPECT_FALSE(g.take_loc_lost_edge(0.1));
  g.on_status(0.2, 2);
  EXPECT_TRUE(g.take_loc_lost_edge(0.2));
  EXPECT_FALSE(g.take_loc_lost_edge(0.3));
  g.on_status(0.4, 0); g.take_loc_lost_edge(0.4);
  EXPECT_TRUE(g.take_loc_lost_edge(1.5));  // status went stale
}

TEST(GateLogic, CancelRequestRetriesUntilServiceReady) {  // R5 (a)
  GateLogic g(cancelAfter(0.0)); g.on_status(0.0, 0);
  EXPECT_FALSE(g.take_cancel_request(0.1, true));
  g.on_status(0.2, 2);
  EXPECT_FALSE(g.take_cancel_request(0.2, false));
  EXPECT_FALSE(g.take_cancel_request(0.3, false));
  EXPECT_TRUE(g.take_cancel_request(0.4, true));
  EXPECT_FALSE(g.take_cancel_request(0.5, true));
}

TEST(GateLogic, CancelRequestClearedIfLocRecoversFirst) {  // R5 (b)
  GateLogic g(cancelAfter(0.0)); g.on_status(0.0, 0);
  EXPECT_FALSE(g.take_cancel_request(0.1, true));
  g.on_status(0.2, 2);
  EXPECT_FALSE(g.take_cancel_request(0.2, false));
  g.on_status(0.3, 0);
  EXPECT_FALSE(g.take_cancel_request(0.3, false));
  EXPECT_FALSE(g.take_cancel_request(0.4, true));
}

TEST(GateLogic, CancelRequestFiresOncePerEpisode) {  // R5 (c)
  GateLogic g(cancelAfter(0.0)); g.on_status(0.0, 0);
  EXPECT_FALSE(g.take_cancel_request(0.1, true));
  g.on_status(0.2, 2);
  EXPECT_TRUE(g.take_cancel_request(0.2, true));
  EXPECT_FALSE(g.take_cancel_request(0.3, true));
  g.on_status(0.4, 0);
  EXPECT_FALSE(g.take_cancel_request(0.4, true));
  g.on_status(0.5, 2);
  EXPECT_TRUE(g.take_cancel_request(0.5, true));
}

TEST(GateLogic, DefaultCancelAfterIs2s) { EXPECT_DOUBLE_EQ(GateLogic().params().cancel_after_s, 2.0); }

TEST(GateLogic, R12a1sStatusGapZerosOutputButNoCancel) {
  GateLogic g;
  auto d0 = drive(g, 0.0, 5.0, 0.1);
  EXPECT_TRUE(d0.fired.empty()); EXPECT_EQ(d0.reasons, std::set<std::string>{"ok"});
  auto d1 = drive(g, 5.05, 6.0);
  EXPECT_TRUE(d1.reasons.count("stale_status"));
  expectZero(g.output(6.0), "stale_status");
  auto d2 = drive(g, 6.05, 8.0, 0.1);
  EXPECT_TRUE(d1.fired.empty()); EXPECT_TRUE(d2.fired.empty()); EXPECT_EQ(g.output(8.0).second, "ok");
}

TEST(GateLogic, R12bContinuous2_5sLossCancelsExactlyOnceAfter2s) {
  GateLogic g;
  drive(g, 0.0, 1.0, 0.1);
  auto d = drive(g, 1.05, 4.0);
  const double t_lost = 1.55;
  EXPECT_EQ(g.output(1.55).second, "stale_status");
  ASSERT_EQ(d.fired.size(), 1u);
  EXPECT_GE(d.fired[0], t_lost + 2.0 - 1e-9);
  EXPECT_LE(d.fired[0], t_lost + 2.0 + DT + 1e-9);
}

TEST(GateLogic, R12bNotLocalizedAlsoWaits2s) {
  GateLogic g;
  drive(g, 0.0, 1.0, 0.1);
  auto d = drive(g, 1.05, 3.55, 0.1, 2);
  EXPECT_EQ(d.reasons, std::set<std::string>{"not_localized"});
  ASSERT_EQ(d.fired.size(), 1u); EXPECT_NEAR(d.fired[0], 3.05, 1e-9);
}

TEST(GateLogic, R12cRecoveryResetsTheLossTimer) {
  GateLogic g;
  drive(g, 0.0, 1.0, 0.1, 0);
  auto f1 = drive(g, 1.05, 2.5, 0.1, 2);
  auto f2 = drive(g, 2.55, 3.0, 0.1, 0);
  EXPECT_EQ(f2.reasons, std::set<std::string>{"ok"});
  auto f3 = drive(g, 3.05, 4.05, 0.1, 2);
  EXPECT_TRUE(f1.fired.empty()); EXPECT_TRUE(f2.fired.empty()); EXPECT_TRUE(f3.fired.empty());
}

TEST(GateLogic, R12dRetryUntilReadyAtDefault) {
  GateLogic g;
  drive(g, 0.0, 1.0, 0.1);
  auto f1 = drive(g, 1.05, 3.5, 0.1, 2, false);
  auto f2 = drive(g, 3.55, 5.0, 0.1, 2, true);
  EXPECT_TRUE(f1.fired.empty());
  ASSERT_EQ(f2.fired.size(), 1u); EXPECT_NEAR(f2.fired[0], 3.55, 1e-9);
}

TEST(GateLogic, R12dRecoveryWhilePendingClearsAtDefault) {
  GateLogic g;
  drive(g, 0.0, 1.0, 0.1);
  auto f1 = drive(g, 1.05, 3.5, 0.1, 2, false);
  auto f2 = drive(g, 3.55, 4.0, 0.1, 0, true);
  EXPECT_TRUE(f1.fired.empty()); EXPECT_TRUE(f2.fired.empty());
}

TEST(GateLogic, R12dOncePerEpisodeAtDefault) {
  GateLogic g;
  drive(g, 0.0, 1.0, 0.1);
  auto f1 = drive(g, 1.05, 6.0, 0.1, 2);
  drive(g, 6.05, 7.0, 0.1, 0);
  auto f2 = drive(g, 7.05, 9.5, 0.1, 2);
  ASSERT_EQ(f1.fired.size(), 1u); EXPECT_NEAR(f1.fired[0], 3.05, 1e-9);
  ASSERT_EQ(f2.fired.size(), 1u); EXPECT_NEAR(f2.fired[0], 9.05, 1e-9);
}

TEST(GateLogic, R12NoCancelBeforeFirstOk) {
  GateLogic g;
  auto d = drive(g, 0.0, 5.0);
  EXPECT_TRUE(d.fired.empty()); EXPECT_EQ(d.reasons, std::set<std::string>{"no_status"});
}

TEST(GateLogic, CapsClampWhenSet) {  // Plan 5a: Tracer 0.2 m/s, 0.6 rad/s, no reversing
  GateParams p; p.max_vx = 0.2; p.max_wz = 0.6;
  GateLogic g(p); g.on_status(0.0, 0);
  g.on_cmd(0.0, 0.3, 0.0, -0.8);
  auto o = g.output(0.1); expectTwist(o.first, 0.2, 0.0, -0.6); EXPECT_EQ(o.second, "ok");
  g.on_cmd(0.1, -0.1, 0.0, 0.1);
  o = g.output(0.2); expectTwist(o.first, 0.0, 0.0, 0.1); EXPECT_EQ(o.second, "ok");
}

TEST(GateLogic, NoCapsByDefault) {
  GateLogic g; g.on_status(0.0, 0); g.on_cmd(0.0, 0.9, 0.0, 2.0);
  auto o = g.output(0.1); expectTwist(o.first, 0.9, 0.0, 2.0); EXPECT_EQ(o.second, "ok");
}

TEST(GateLogic, MinVxAllowsReverseToFloor) {  // Ackermann: max_vx 0.3, min_vx -0.2
  GateParams p; p.max_vx = 0.3; p.min_vx = -0.2;
  GateLogic g(p); g.on_status(0.0, 0);
  g.on_cmd(0.0, -0.5, 0.0, 0.0);
  auto o = g.output(0.1); expectTwist(o.first, -0.2, 0.0, 0.0); EXPECT_EQ(o.second, "ok");
  g.on_cmd(0.1, -0.1, 0.0, 0.0);
  o = g.output(0.2); expectTwist(o.first, -0.1, 0.0, 0.0); EXPECT_EQ(o.second, "ok");
}

TEST(GateLogic, NoMinVxStillForwardOnly) {  // differential: no min_vx -> reverse clamped to 0 (as CapsClampWhenSet)
  GateParams p; p.max_vx = 0.3;
  GateLogic g(p); g.on_status(0.0, 0);
  g.on_cmd(0.0, -0.1, 0.0, 0.0);
  auto o = g.output(0.1); expectTwist(o.first, 0.0, 0.0, 0.0); EXPECT_EQ(o.second, "ok");
}

// W7 (plan 4 wrap-up): vy is capped by max_vy; the default 0 forces it to 0, with or without the other caps
TEST(GateLogic, VyForcedToZeroByDefault) {
  EXPECT_DOUBLE_EQ(GateParams().max_vy, 0.0);
  GateLogic g; g.on_status(0.0, 0); g.on_cmd(0.0, 0.3, 0.4, 0.1);
  auto o = g.output(0.1); expectTwist(o.first, 0.3, 0.0, 0.1); EXPECT_EQ(o.second, "ok");
  GateParams p; p.max_vx = 0.2; p.max_wz = 0.6;
  GateLogic c(p); c.on_status(0.0, 0); c.on_cmd(0.0, 0.1, -0.4, 0.1);
  o = c.output(0.1); expectTwist(o.first, 0.1, 0.0, 0.1);
}

TEST(GateLogic, MaxVyClampsBothWays) {
  GateParams p; p.max_vy = 0.25;
  GateLogic g(p); g.on_status(0.0, 0);
  g.on_cmd(0.0, 0.0, 0.4, 0.0);
  auto o = g.output(0.1); expectTwist(o.first, 0.0, 0.25, 0.0);
  g.on_cmd(0.1, 0.0, -0.4, 0.0);
  o = g.output(0.2); expectTwist(o.first, 0.0, -0.25, 0.0);
  g.on_cmd(0.2, 0.0, 0.1, 0.0);
  o = g.output(0.3); expectTwist(o.first, 0.0, 0.1, 0.0);
}
