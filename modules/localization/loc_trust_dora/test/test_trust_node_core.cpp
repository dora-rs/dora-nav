// TrustNodeCore (Plan 7 M3 final review I2 / I4): the loc_trust_dora node's logic. The status is re-judged on every
// stamped input at the data clock (newest stamp), so a stopped odometry is reported (lio stale) while hdl / clouds keep
// coming, and an odometry clock jump / restart resets everything.
#include <gtest/gtest.h>

#include <cmath>

#include "trust_node_core.h"

using namespace loc_trust_dora;

namespace {
struct Feed {
  TrustNodeCore c{TrustParams{1.0, 10.0}, [] { LioParams p; p.require_scan = true; return p; }(), HdlSignalParams{}};
  void tick(double t, bool odom = true, bool hdl = true) {   // one 10 Hz frame of the chain
    if (odom) { c.onOdom(t, {0.1 * t, 0, 0}); c.onCloud(t); }
    if (hdl) { c.onMapPose(t + 0.05, "CORRECTED", 0.01, 0.4, 4.0); c.onMapOdom(t + 0.05, {0.3, 0.2, 0.05}); }
  }
};
}  // namespace

TEST(TrustNodeCore, SettledChainIsOk) {
  Feed f; f.c.onInitialPose(0.0);
  std::optional<TrustStatus> last;
  for (double t = 0.0; t < 3.0; t += 0.1) { f.tick(t); if (auto s = f.c.poll()) last = s; }
  ASSERT_TRUE(last);
  EXPECT_EQ(last->status, 0) << last->reason;
}

TEST(TrustNodeCore, OdomStopIsReportedWhileHdlContinues) {   // I4: Super-LIO hangs, the lidar and hdl keep running
  Feed f; f.c.onInitialPose(0.0);
  double t = 0.0;
  for (; t < 3.0; t += 0.1) { f.tick(t); f.c.poll(); }
  std::optional<TrustStatus> s;
  for (int k = 0; k < 10; ++k) { t += 0.1; f.tick(t, false, true); if (auto p = f.c.poll()) s = p; }   // 1 s, no odom
  ASSERT_TRUE(s);
  EXPECT_EQ(s->status, 2);
  EXPECT_EQ(s->lio_reason, "stale");
}

TEST(TrustNodeCore, ClockJumpResets) {   // I2: bag loop / sensor clock reset -> wait for a new initial pose
  Feed f; f.c.onInitialPose(0.0);
  for (double t = 0.0; t < 3.0; t += 0.1) { f.tick(t); f.c.poll(); }
  f.tick(0.5);
  const auto s = f.c.poll();
  ASSERT_TRUE(s);
  EXPECT_EQ(s->reason, "no_initialpose");
  EXPECT_EQ(f.c.restarts(), 1u);
}

TEST(TrustNodeCore, OdomGapResets) {   // I2: Super-LIO restarted in a new odom frame without a clock jump
  Feed f; f.c.onInitialPose(0.0);
  double t = 0.0;
  for (; t < 3.0; t += 0.1) { f.tick(t); f.c.poll(); }
  f.tick(t + 1.0);
  const auto s = f.c.poll();
  ASSERT_TRUE(s);
  EXPECT_EQ(s->reason, "no_initialpose");
}

TEST(TrustNodeCore, PollRateLimited) {   // at most one status per 0.05 s of data time
  Feed f; f.c.onInitialPose(0.0);
  f.tick(1.0);
  EXPECT_TRUE(f.c.poll());
  f.c.onCloud(1.01);
  EXPECT_FALSE(f.c.poll());
}
