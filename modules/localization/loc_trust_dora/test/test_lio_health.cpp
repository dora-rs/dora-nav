// LioHealth: line-by-line port of superlio_stack superlio_nav/test/test_lio_health.py (Plan 7 M3 task 2).
// Not ported: test_jump_cancels_the_goal_through_the_gate (GateLogic is Plan 7 M4).
#include <gtest/gtest.h>

#include <cmath>
#include <utility>

#include "lio_health.h"

using loc_trust_dora::LioHealth;
using loc_trust_dora::LioParams;

namespace {
using St = std::pair<int, std::string>;
const St OK{0, "ok"};
double rad(double d) { return d * M_PI / 180.0; }
LioParams requireScan() { LioParams p; p.require_scan = true; return p; }
}  // namespace

TEST(LioHealth, NoOdomIsNotNormal) { LioHealth h; EXPECT_EQ(h.status(0.1), (St{2, "no_odom"})); }
TEST(LioHealth, FreshOdomIsNormal) { LioHealth h; h.on_odom(0.0, 0, 0, 0); EXPECT_EQ(h.status(0.1), OK); }
TEST(LioHealth, StaleAfterHalfSecond) { LioHealth h; h.on_odom(0.0, 0, 0, 0); EXPECT_EQ(h.status(0.6), (St{2, "stale"})); }
TEST(LioHealth, PositionJumpThenRecover) {
  LioParams p; p.recover_s = 1.0; LioHealth h(p);
  h.on_odom(0.0, 0, 0, 0); h.on_odom(0.1, 0.4, 0, 0);
  EXPECT_EQ(h.status(0.1), (St{2, "jump"}));
  double x = 0.4, t = 0.1;
  while (t < 1.05 - 1e-9) {
    t = std::round((t + 0.1) * 1000.0) / 1000.0; x += 0.02;
    h.on_odom(t, x, 0, 0);
    if (t <= 1.05) EXPECT_EQ(h.status(t), (St{2, "jump"})) << t;
  }
  h.on_odom(1.15, x + 0.02, 0, 0);
  EXPECT_EQ(h.status(1.15), OK);
}
TEST(LioHealth, YawJump20Deg) {
  LioHealth h; h.on_odom(0.0, 0, 0, 0); h.on_odom(0.1, 0, 0, rad(20.0));
  EXPECT_EQ(h.status(0.1), (St{2, "jump"}));
}
TEST(LioHealth, YawWrapIsNotJump) {
  LioHealth h; h.on_odom(0.0, 0, 0, rad(179.0)); h.on_odom(0.1, 0, 0, rad(-179.0));
  EXPECT_EQ(h.status(0.1), OK);
}
TEST(LioHealth, NormalMotionIsNotJump) {
  LioHealth h;
  for (int k = 0; k < 30; ++k) {
    const double t = 0.1 * k;
    h.on_odom(t, 0.2 * t, 0, std::atan2(std::sin(0.6 * t), std::cos(0.6 * t)));
    EXPECT_EQ(h.status(t), OK) << t;
  }
}
TEST(LioHealth, ScanRequiredNoneYet) {
  LioHealth h(requireScan()); h.on_odom(0.0, 0, 0, 0);
  EXPECT_EQ(h.status(0.1), (St{2, "no_scan"}));
}
TEST(LioHealth, ScanFreshIsNormalAndStaleIsNot) {
  LioHealth h(requireScan()); h.on_odom(0.0, 0, 0, 0); h.on_scan(0.0);
  EXPECT_EQ(h.status(0.1), OK);
  h.on_odom(0.6, 0, 0, 0);
  EXPECT_EQ(h.status(0.6), (St{2, "scan_stale"}));
}
TEST(LioHealth, ScanNotRequiredByDefault) { LioHealth h; h.on_odom(0.0, 0, 0, 0); EXPECT_EQ(h.status(0.1), OK); }
