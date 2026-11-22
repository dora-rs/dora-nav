// The two pair tests M3 left for the gate (superlio_nav test_loc_trust.py::test_jump_cancels_goal_through_gate,
// test_lio_health.py::test_jump_cancels_the_goal_through_the_gate), against loc_trust_dora's C++ ports.
#include <cmath>

#include <gtest/gtest.h>

#include "gate_logic.h"
#include "lio_health.h"
#include "loc_trust.h"

using cmd_gate_dora::GateLogic;

namespace {
double r3(double x) { return std::round(x * 1e3) / 1e3; }
void good(loc_trust_dora::LocTrust& lt, double t, double mox) {  // one tick of healthy inputs, map->odom at (mox, 0, 0)
  if (t == 0.0) lt.on_initialpose(t);
  lt.on_lio_health(t, 0);
  lt.on_mcl_status(t, 0, 0.9);
  lt.on_pose(t, 0.02, 0.02, 1.0 * M_PI / 180.0);
  lt.on_map_odom(t, mox, 0.0, 0.0);
}
}  // namespace

TEST(GateWithLocTrust, JumpCancelsGoalThroughGate) {
  loc_trust_dora::LocTrust lt; GateLogic g;
  double cancelled = -1, t = 0.0;
  while (t < 6.0 && cancelled < 0) {
    good(lt, t, t >= 3.0 ? 0.3 : 0.0);
    g.on_status(t, lt.status(t).first); g.on_cmd(t, 0.2, 0.0, 0.0);
    if (g.take_cancel_request(t, true)) cancelled = t;
    t = r3(t + 0.05);
  }
  ASSERT_GE(cancelled, 0.0);
  EXPECT_GE(cancelled, 4.95); EXPECT_LE(cancelled, 5.2);  // jump at 3.0 + the gate's 2.0 s
}

TEST(GateWithLioHealth, JumpCancelsTheGoalThroughTheGate) {
  loc_trust_dora::LioHealth h; GateLogic g;  // both at their defaults, as on the robot
  h.on_odom(0.0, 0.0, 0.0, 0.0);
  double cancelled = -1, t = 0.0;
  while (t < 5.0 && cancelled < 0) {
    t = r3(t + 0.05);
    const double x = t >= 1.0 ? 0.5 : 0.0;  // the odom origin jumps by 0.5 m at t = 1.0 s
    h.on_odom(t, x + 0.01 * t, 0.0, 0.0);
    g.on_status(t, h.status(t).first);
    g.on_cmd(t, 0.2, 0.0, 0.0);
    if (g.take_cancel_request(t, true)) cancelled = t;
  }
  ASSERT_GE(cancelled, 0.0);
  EXPECT_GE(cancelled, 2.9); EXPECT_LE(cancelled, 3.2);
}
