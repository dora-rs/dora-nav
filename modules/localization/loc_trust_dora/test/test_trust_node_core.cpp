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


TEST(TrustNodeCore, FastSessionRestartWaitsForNewAutomaticInitialPose) {
  Feed f;
  f.c.onOdom(0,{0,0,0},{},"process-a");
  f.c.onInitialPose(0,"process-a");
  double t=0;
  for(;t<3;t+=.1){f.c.onOdom(t,{0,0,0},{},"process-a");f.c.onCloud(t);f.c.onMapPose(t,"CORRECTED",.01,.4,4);f.c.onMapOdom(t,{.3,.2,.05},{},"process-a");}
  ASSERT_EQ(f.c.poll(0)->status,0);
  f.c.onOdom(t,{0,0,0},{},"process-b");
  EXPECT_EQ(f.c.restarts(),1u);
  ASSERT_EQ(f.c.poll(0)->reason,"no_initialpose");
  f.c.onInitialPose(t,"process-a");   // queued automatic pose from the old solve
  EXPECT_EQ(f.c.poll(0)->reason,"no_initialpose");
  f.c.onInitialPose(t);                // missing token cannot bypass a tagged stream
  EXPECT_EQ(f.c.poll(0)->reason,"no_initialpose");
  f.c.onInitialPose(t,{},true);         // a person can always provide a new map pose
  EXPECT_NE(f.c.poll(0)->reason,"no_initialpose");
}

TEST(TrustNodeCore, StaleOrUntaggedTransformCannotRestoreNewSessionTrust) {
  Feed f;f.c.onOdom(0,{0,0,0},{},"process-b");f.c.onInitialPose(0,"process-b");
  double t=0;
  for(;t<3;t+=.1){
    f.c.onOdom(t,{0,0,0},{},"process-b");f.c.onCloud(t);f.c.onMapPose(t,"CORRECTED",.01,.4,4);
    f.c.onMapOdom(t,{999,0,0},{},"process-a");f.c.onMapOdom(t,{999,0,0});
  }
  ASSERT_TRUE(f.c.poll(0));EXPECT_EQ(f.c.poll(0)->reason,"stale");
  for(int k=0;k<30;++k,t+=.1){f.c.onOdom(t,{0,0,0},{},"process-b");f.c.onCloud(t);f.c.onMapPose(t,"CORRECTED",.01,.4,4);f.c.onMapOdom(t,{.3,.2,.05},{},"process-b");}
  EXPECT_EQ(f.c.poll(0)->status,0);
}

namespace {
void feedSession(TrustNodeCore& c, double start, const std::string& session) {
  for(int i=0;i<40;++i) {
    const double t=start+i*.1;
    c.onOdom(t,{0,0,0},{},session);c.onCloud(t);
    c.onMapPose(t,"CORRECTED",.01,.4,4);
    c.onMapOdom(t,{.3,.2,.05},{},session);
  }
}
}
TEST(TrustNodeCore, FutureAutomaticInitialPoseBeforeFirstOdomWaitsForItsSession) {
  Feed f;
  f.c.onInitialPose(1.0,"process-a");
  EXPECT_FALSE(f.c.poll(0));
  feedSession(f.c,1.0,"process-a");
  ASSERT_TRUE(f.c.poll(0));EXPECT_EQ(f.c.poll(0)->status,0);
}
TEST(TrustNodeCore, FutureAutomaticInitialPoseSurvivesRestartInputReordering) {
  Feed f;f.c.onOdom(0,{0,0,0},{},"process-a");f.c.onInitialPose(0,"process-a");
  feedSession(f.c,0,"process-a");ASSERT_EQ(f.c.poll(0)->status,0);
  // Different Dora inputs can deliver loc_refine's one-shot pose before new odom.
  f.c.onInitialPose(4.0,"process-b");
  f.c.onOdom(4.0,{0,0,0},{},"process-b");
  ASSERT_TRUE(f.c.poll(0));EXPECT_NE(f.c.poll(0)->reason,"no_initialpose");
  feedSession(f.c,4.0,"process-b");
  EXPECT_EQ(f.c.restarts(),1u);EXPECT_EQ(f.c.poll(0)->status,0);
}
TEST(TrustNodeCore, LateOldAutomaticInitialPoseNeverInitializesNewSession) {
  Feed f;f.c.onOdom(0,{0,0,0},{},"process-a");f.c.onInitialPose(0,"process-a");
  f.c.onOdom(.1,{0,0,0},{},"process-b");
  f.c.onInitialPose(.1,"process-a");f.c.onInitialPose(.1);
  feedSession(f.c,.1,"process-b");
  ASSERT_TRUE(f.c.poll(0));EXPECT_EQ(f.c.poll(0)->reason,"no_initialpose");
}
TEST(TrustNodeCore, ManualInitialPoseCancelsHeldAutomaticPose) {
  Feed f;f.c.onOdom(0,{0,0,0},{},"process-a");
  f.c.onInitialPose(.1,"process-b");
  f.c.onInitialPose(.1,{},true);
  f.c.onOdom(.1,{0,0,0},{},"process-b");
  EXPECT_EQ(f.c.poll(0)->reason,"no_initialpose");
  f.c.onInitialPose(.1,{},true);
  EXPECT_NE(f.c.poll(0)->reason,"no_initialpose");
}

TEST(TrustNodeCore, SameSessionDropoutStillReportsStaleButKeepsInitialPose) {
  Feed f;
  f.c.onInitialPose(0, "a");
  feedSession(f.c, 0, "a");
  ASSERT_EQ(f.c.poll(0)->status, 0);
  f.c.onMapPose(4.45, "CORRECTED", .01, .4, 4);
  const auto stale = f.c.poll(0);
  ASSERT_TRUE(stale);
  EXPECT_EQ(stale->lio_reason, "stale");
  EXPECT_NE(stale->status, 0);
  for (double t : {4.5, 5.5, 6.55}) {
    f.c.onOdom(t, {}, {}, "a");
    f.c.onCloud(t);
    f.c.onMapPose(t, "CORRECTED", .01, .4, 4);
    f.c.onMapOdom(t, {.3, .2, .05}, {}, "a");
    EXPECT_EQ(f.c.restarts(), 0u);
    EXPECT_EQ(f.c.poll(0)->status, 0);
  }
  f.c.onOdom(8., {}, {}, "a");
  EXPECT_EQ(f.c.restarts(), 1u);
  EXPECT_EQ(f.c.poll(0)->reason, "no_initialpose");
  f.c.onOdom(7.9, {}, {}, "a");
  EXPECT_EQ(f.c.restarts(), 2u);
}
