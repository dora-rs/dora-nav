// LocTrust: line-by-line port of superlio_stack superlio_nav/test/test_loc_trust.py (Plan 7 M3 task 2).
// Not ported: test_jump_cancels_goal_through_gate (GateLogic is Plan 7 M4) and test_initial_pose_comes_from_the_relay
// (checks a ROS topic name; in Dora the initial pose comes straight from loc_refine_dora / a manual source).
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <utility>

#include "loc_trust.h"

using loc_trust_dora::LocTrust;
using loc_trust_dora::Pose2;

namespace {
using St = std::pair<int, std::string>;
const St OK{0, "ok"};
double r3(double v) { return std::round(v * 1000.0) / 1000.0; }
double r4(double v) { return std::round(v * 10000.0) / 10000.0; }
double rad(double d) { return d * M_PI / 180.0; }

void good(LocTrust& lt, double t, Pose2 mo = {0, 0, 0}, bool initial = true) {   // one tick of healthy inputs
  if (initial && t == 0.0) lt.on_initialpose(t);
  lt.on_lio_health(t, 0);
  lt.on_mcl_status(t, 0, 0.9);
  lt.on_pose(t, 0.02, 0.02, rad(1.0));
  lt.on_map_odom(t, mo.x, mo.y, mo.yaw);
}
double settle(LocTrust& lt, double t0 = 0.0, double t1 = 2.2, Pose2 mo = {0, 0, 0}) {   // settle_window_s is 2.0 s
  double t = t0;
  while (t <= t1 + 1e-9) { good(lt, t, mo); t = r3(t + 0.05); }
  return t1;
}

const Pose2 P_ODOM{3.0, 0.8, 0.3};   // robot pose in odom, ~3.1 m from the odom origin
Pose2 rot_about_robot(double deg, Pose2 p = P_ODOM) {   // map->odom rotated about the robot's map position
  const double d = rad(deg), c = std::cos(d), s = std::sin(d);
  return {p.x - (c * p.x - s * p.y), p.y - (s * p.x + c * p.y), d};
}
void good_at(LocTrust& lt, double t, Pose2 mo, Pose2 ob = P_ODOM) {
  if (t == 0.0) lt.on_initialpose(t);
  lt.on_lio_health(t, 0); lt.on_mcl_status(t, 0, 0.9); lt.on_pose(t, 0.02, 0.02, rad(1.0));
  lt.on_map_odom(t, mo.x, mo.y, mo.yaw, ob);
}
double settle_at(LocTrust& lt, double t1 = 2.2, Pose2 mo = {0, 0, 0}) {
  double t = 0.0;
  while (t <= t1 + 1e-9) { good_at(lt, t, mo); t = r3(t + 0.05); }
  return t1;
}
int run_turning(LocTrust& lt, double t, double deg_step, double rate_dps, int n = 40, int step_at = 10) {
  int first = -1; const double t0 = t;
  for (int k = 0; k < n; ++k) {
    t = r3(t + 0.05);
    const Pose2 ob{P_ODOM.x, P_ODOM.y, P_ODOM.yaw + rad(rate_dps) * (t - t0)};
    good_at(lt, t, rot_about_robot(k >= step_at ? deg_step : 0.0, ob), ob);
    if (lt.status(t) == St{2, "jump"} && first < 0) first = k;
  }
  return first;
}
}  // namespace

TEST(LocTrust, NoInitialposeIsNotNormal) {
  LocTrust lt; good(lt, 0.0, {0, 0, 0}, false);
  EXPECT_EQ(lt.status(0.05), (St{2, "no_initialpose"}));
}
TEST(LocTrust, AllGoodIsNormal) { LocTrust lt; const double t = settle(lt); EXPECT_EQ(lt.status(t), OK); }
TEST(LocTrust, LioHealthBadWins) {
  LocTrust lt; good(lt, 0.0); lt.on_lio_health(0.0, 2);
  EXPECT_EQ(lt.status(0.05), (St{2, "lio:2"}));
}
TEST(LocTrust, StaleInputs) {
  LocTrust lt; good(lt, 0.0);
  for (double t : {0.5, 1.0}) { lt.on_lio_health(t, 0); lt.on_mcl_status(t, 0, 0.9); lt.on_map_odom(t, 0, 0, 0); }
  EXPECT_EQ(lt.status(1.1), (St{2, "stale"}));   // pose last at 0.0 s
}
TEST(LocTrust, MclStatusNotNormal) {
  LocTrust lt; good(lt, 0.0); lt.on_mcl_status(0.0, 2, 0.9);
  EXPECT_EQ(lt.status(0.05), (St{2, "mcl_status"}));
}
TEST(LocTrust, LowMatchRatio) {
  LocTrust lt; good(lt, 0.0); lt.on_mcl_status(0.0, 0, 0.3);
  EXPECT_EQ(lt.status(0.05), (St{2, "low_match"}));
}
TEST(LocTrust, LargeStd) {
  LocTrust lt; good(lt, 0.0); lt.on_pose(0.0, 0.2, 0.02, 0.01);
  EXPECT_EQ(lt.status(0.05), (St{2, "large_std"}));
  lt.on_pose(0.0, 0.02, 0.02, rad(8.0));
  EXPECT_EQ(lt.status(0.05), (St{2, "large_std"}));
}
TEST(LocTrust, MapOdomJumpHolds3s) {
  LocTrust lt; double t = 0.0;
  while (t < 3.0) { good(lt, t); t = r3(t + 0.05); }
  for (double tj : {3.0, 3.05, 3.1}) good(lt, tj, {0.2, 0, 0});   // median of 5: a step shows after 3 samples
  EXPECT_EQ(lt.status(3.1), (St{2, "jump"}));
  t = 3.1;
  while (t < 9.2) {
    t = r3(t + 0.05); good(lt, t, {0.2, 0, 0});
    if (t <= 6.9) EXPECT_EQ(lt.status(t), (St{2, "jump"})) << t;
    else if (t >= 7.1 && t <= 8.8) EXPECT_EQ(lt.status(t), (St{2, "converging"})) << t;
  }
  EXPECT_EQ(lt.status(9.2), OK);
}
TEST(LocTrust, ConvergingRightAfterInitialpose) {
  LocTrust lt; good(lt, 0.0);
  EXPECT_EQ(lt.status(0.05), (St{2, "converging"}));
}
TEST(LocTrust, ConvergingWhileMapOdomStillMoves) {
  LocTrust lt; double t = 0.0;
  while (t < 5.0) {
    good(lt, t, {0.5 - 0.1 * t, 0, 0});
    EXPECT_EQ(lt.status(t), (St{2, "converging"})) << t;
    t = r3(t + 0.05);
  }
}
TEST(LocTrust, SettlesAfterASteadyWindow) {
  LocTrust lt; double t = 0.0;
  while (t < 2.0) { good(lt, t, {0.2 - 0.1 * t, 0, 0}); t = r3(t + 0.05); }
  t = settle(lt, t, t + 2.1, {0, 0, 0});
  EXPECT_EQ(lt.status(t), OK);
}
TEST(LocTrust, SlowMapOdomDriftIsNotJump) {
  LocTrust lt; double t = settle(lt); const double t0 = t;
  while (t < t0 + 5.0) {
    t = r3(t + 0.05); const double d = t - t0;
    good(lt, t, {0.02 * d, 0, rad(0.5) * d});
    EXPECT_EQ(lt.status(t), OK) << t;
  }
}
TEST(LocTrust, NewInitialposeResetsJump) {
  LocTrust lt; settle(lt, 0.0, 2.4);
  for (double tj : {2.45, 2.5, 2.55}) good(lt, tj, {0.5, 0, 0});
  EXPECT_EQ(lt.status(2.55), (St{2, "jump"}));
  lt.on_initialpose(2.6);
  good(lt, 2.6, {0.5, 0, 0}); good(lt, 2.7, {1.0, 0, 0});
  EXPECT_EQ(lt.status(2.7), (St{2, "converging"}));   // not "jump": the new pose reset it
  const double t = settle(lt, 2.8, 5.0, {1.0, 0, 0});
  EXPECT_EQ(lt.status(t), OK);
}
TEST(LocTrust, AShortPauseWhileConvergingIsNotSettled) {
  LocTrust lt; double t = 0.0;
  while (t < 1.0) { good(lt, t, {0.5 - 0.3 * t, 0, 0}); t = r3(t + 0.05); }
  while (t < 2.2) { good(lt, t, {0.2, 0, 0}); t = r3(t + 0.05); }   // pause at 0.2 m off
  EXPECT_EQ(lt.status(t), (St{2, "converging"}));
  while (t < 4.5) { good(lt, t, {0.2, 0, 0}); t = r3(t + 0.05); }
  EXPECT_EQ(lt.status(t), OK);
}
TEST(LocTrust, SettlesWithJitteredTimestamps) {
  // Python used random.Random(seed).gauss(0, 0.002); same seeds 0..19 with std::mt19937 + normal(0, 0.002) --
  // a different sequence, the same property (ok after 1.9-2.3 s)
  for (unsigned seed = 0; seed < 20; ++seed) {
    std::mt19937 rng(seed); std::normal_distribution<double> nd(0.0, 0.002);
    LocTrust lt; double t = 0.0, ok_at = -1;
    while (t < 6.0) {
      good(lt, t);
      if (ok_at < 0 && lt.status(t) == OK) ok_at = t;
      t = r4(t + 0.05 + nd(rng));
    }
    EXPECT_TRUE(ok_at >= 1.9 && ok_at <= 2.3) << seed << " " << ok_at;
  }
}
TEST(LocTrust, AfterAJumpItMustSettleAgain) {
  LocTrust lt; double t = settle(lt);
  for (int k = 0; k < 3; ++k) { t = r3(t + 0.05); good(lt, t, {0.3, 0, 0}); }
  while (t < 9.0) {
    t = r3(t + 0.05); good(lt, t, {0.3 + 0.08 * std::fmod(t, 1.0), 0, 0});   // 8 cm > settle_m 5 cm
    EXPECT_EQ(lt.status(t).first, 2) << t;
  }
  while (t < 11.5) { t = r3(t + 0.05); good(lt, t, {0.31, 0, 0}); }
  EXPECT_EQ(lt.status(t), OK);
}
TEST(LocTrust, DefaultMatchRatioThresholdIsStrict) {
  LocTrust lt; const double t = settle(lt); lt.on_mcl_status(t, 0, 0.7);
  EXPECT_EQ(lt.status(t), (St{2, "low_match"}));
}
TEST(LocTrust, ComposeMapOdomFromUnfilteredPose) {
  Pose2 m = loc_trust_dora::compose_map_odom({1.0, 2.0, rad(90)}, {0.5, 0.0, 0.0});
  EXPECT_NEAR(m.x, 1.0, 1e-9); EXPECT_NEAR(m.y, 1.5, 1e-9); EXPECT_NEAR(m.yaw, rad(90), 1e-9);
  m = loc_trust_dora::compose_map_odom({2.0, 0.0, 0.0}, {1.0, 0.0, rad(90)});
  EXPECT_NEAR(m.x, 2.0, 1e-9); EXPECT_NEAR(m.y, 1.0, 1e-9); EXPECT_NEAR(m.yaw, rad(-90), 1e-9);
}
TEST(LocTrust, SingleSampleSpikeIsNotAJump) {
  LocTrust lt; double t = settle(lt);
  for (int k = 0; k < 40; ++k) {
    t = r3(t + 0.05); good(lt, t, k == 10 ? Pose2{0.3, 0, 0} : Pose2{0, 0, 0});
    EXPECT_EQ(lt.status(t), OK) << t;
  }
}
TEST(LocTrust, Persistent15cmStepIsAJump) {
  LocTrust lt; double t = settle(lt); int hit = -1;
  for (int k = 0; k < 10; ++k) {
    t = r3(t + 0.05); good(lt, t, {0.16, 0, 0});
    if (lt.status(t) == St{2, "jump"}) { hit = k; break; }
  }
  EXPECT_TRUE(hit >= 0 && hit <= 3) << hit;
}
TEST(LocTrust, YawCorrectionFarFromOdomOriginIsNotAJump) {
  LocTrust lt; double t = settle_at(lt); ASSERT_EQ(lt.status(t), OK);
  const Pose2 mo = rot_about_robot(3.5);
  ASSERT_GT(std::hypot(mo.x, mo.y), 0.15);
  for (int k = 0; k < 40; ++k) { t = r3(t + 0.05); good_at(lt, t, mo); EXPECT_EQ(lt.status(t), OK) << t; }
}
TEST(LocTrust, RobotCentric16cmStepFarFromOdomOriginIsAJump) {
  LocTrust lt; double t = settle_at(lt); int hit = -1;
  for (int k = 0; k < 10; ++k) {
    t = r3(t + 0.05); good_at(lt, t, {0.16, 0, 0});
    if (lt.status(t) == St{2, "jump"}) { hit = k; break; }
  }
  EXPECT_TRUE(hit >= 0 && hit <= 3) << hit;
}
TEST(LocTrust, YawStepOver4degIsStillAJumpFarFromOdomOrigin) {
  LocTrust lt; double t = settle_at(lt); int hit = -1;
  for (int k = 0; k < 10; ++k) {
    t = r3(t + 0.05); good_at(lt, t, rot_about_robot(4.5));
    if (lt.status(t) == St{2, "jump"}) { hit = k; break; }
  }
  EXPECT_TRUE(hit >= 0 && hit <= 3) << hit;
}
TEST(LocTrust, SettlesDespiteSmallYawWobbleFarFromOdomOrigin) {
  LocTrust lt; double t = 0.0;
  while (t <= 2.6 + 1e-9) { good_at(lt, t, rot_about_robot(static_cast<int>(t * 20) % 2 ? 1.0 : 0.0)); t = r3(t + 0.05); }
  EXPECT_EQ(lt.status(t), OK);
}
TEST(LocTrust, YawCorrectionUnderRotatingThresholdWhileTurningIsNotAJump) {
  LocTrust lt; const double t = settle_at(lt);
  EXPECT_EQ(run_turning(lt, t, 5.5, 15.0), -1);
}
TEST(LocTrust, SameYawStepWhileNotTurningIsAJump) {
  LocTrust lt; const double t = settle_at(lt); const int first = run_turning(lt, t, 5.5, 0.0);
  EXPECT_TRUE(first >= 0 && first <= 13) << first;
}
TEST(LocTrust, YawStepOverRotatingThresholdWhileTurningIsAJump) {
  LocTrust lt; const double t = settle_at(lt); const int first = run_turning(lt, t, 8.0, 15.0);
  EXPECT_TRUE(first >= 0 && first <= 13) << first;
}
TEST(LocTrust, SlowTurnKeepsTheStrictThreshold) {
  LocTrust lt; const double t = settle_at(lt); const int first = run_turning(lt, t, 5.5, 3.0);
  EXPECT_TRUE(first >= 0 && first <= 13) << first;
}
