#include "velocity_smoother.h"

#include <cmath>
#include <gtest/gtest.h>
#include <limits>

using namespace velocity_smoother;

namespace {

SmootherParams makeBaseParams() {
  SmootherParams p;
  p.enabled = true;
  p.default_dt_s = 0.05;
  p.max_dt_s = 0.25;
  p.max_velocity = {0.5, 0.0, 1.0};
  p.min_velocity = {0.0, 0.0, -1.0};
  p.max_accel = {1.0, 0.0, 2.0};
  p.max_decel = {-2.0, 0.0, -2.0};
  return p;
}

}  // namespace

TEST(VelocitySmoother, SingleAxisAccelAndDecelRamp) {
  auto p = makeBaseParams();
  VelocitySmoother smoother(p);

  // First tick uses default_dt_s = 0.05 -> 0 + 1.0 * 0.05 = 0.05
  auto v1 = smoother.smooth(1.00, {0.5, 0.0, 0.0});
  EXPECT_NEAR(v1.vx, 0.05, 1e-9);

  // Second tick dt = 0.05 -> 0.10
  auto v2 = smoother.smooth(1.05, {0.5, 0.0, 0.0});
  EXPECT_NEAR(v2.vx, 0.10, 1e-9);

  // Ramp up to 0.40 over 6 more ticks
  double t = 1.05;
  Twist2D v = v2;
  for (int i = 0; i < 6; ++i) {
    t += 0.05;
    v = smoother.smooth(t, {0.4, 0.0, 0.0});
  }
  EXPECT_NEAR(v.vx, 0.40, 1e-9);

  // Decel from 0.40 toward 0 with max_decel = -2.0, dt = 0.05 -> 0.30
  auto vd = smoother.smooth(t + 0.05, {0.0, 0.0, 0.0});
  EXPECT_NEAR(vd.vx, 0.30, 1e-9);
}

TEST(VelocitySmoother, ZeroCrossingUsesDecelThenAccel) {
  auto p = makeBaseParams();
  p.min_velocity = {-0.5, 0.0, -1.0};
  p.max_accel = {1.0, 0.0, 2.0};
  p.max_decel = {-4.0, 0.0, -2.0};
  VelocitySmoother smoother(p);

  // Ramp up to vx = 0.10 in two ticks
  smoother.smooth(1.00, {0.10, 0.0, 0.0});
  auto v_pos = smoother.smooth(1.05, {0.10, 0.0, 0.0});
  ASSERT_NEAR(v_pos.vx, 0.10, 1e-9);

  // Target -0.30 with dt = 0.05:
  // 0.025s to decelerate 0.10 -> 0.0 at -4.0 m/s^2,
  // remaining 0.025s to accelerate 0.0 -> -0.025 at -1.0 m/s^2.
  auto v_cross = smoother.smooth(1.10, {-0.30, 0.0, 0.0});
  EXPECT_NEAR(v_cross.vx, -0.025, 1e-9);

  // Symmetric reverse-to-forward crossing: reach -0.10 then command +0.30
  auto v_neg = smoother.smooth(1.15, {-0.10, 0.0, 0.0});
  v_neg = smoother.smooth(1.20, {-0.10, 0.0, 0.0});
  ASSERT_NEAR(v_neg.vx, -0.10, 1e-9);
  auto v_cross_pos = smoother.smooth(1.25, {0.30, 0.0, 0.0});
  EXPECT_NEAR(v_cross_pos.vx, 0.025, 1e-9);
}

TEST(VelocitySmoother, ScaleVelocitiesPreservesCurvatureAndHandlesZeroAxis) {
  auto p = makeBaseParams();
  p.scale_velocities = true;
  p.max_accel = {0.5, 0.0, 2.0};
  p.max_decel = {-0.5, 0.0, -2.0};
  VelocitySmoother smoother(p);

  // From (0,0,0) toward (0.20, 0.0, 0.40) with dt = 0.05:
  // vx allowed dv = 0.025 => eta = 0.025 / 0.20 = 0.125
  // wz scaled by 0.125 => 0.05, curvature wz/vx == 2.0, vy == 0, no NaN
  auto v = smoother.smooth(1.00, {0.20, 0.0, 0.40});
  EXPECT_TRUE(std::isfinite(v.vx));
  EXPECT_TRUE(std::isfinite(v.vy));
  EXPECT_TRUE(std::isfinite(v.wz));
  EXPECT_NEAR(v.vx, 0.025, 1e-9);
  EXPECT_NEAR(v.vy, 0.0, 1e-9);
  EXPECT_NEAR(v.wz, 0.05, 1e-9);
  EXPECT_NEAR(v.wz / v.vx, 2.0, 1e-9);
}

TEST(VelocitySmoother, DeadbandZerosSmallTarget) {
  auto p = makeBaseParams();
  p.deadband_velocity = {0.03, 0.0, 0.05};
  VelocitySmoother smoother(p);

  auto v = smoother.smooth(1.00, {0.02, 0.0, 0.04});
  EXPECT_DOUBLE_EQ(v.vx, 0.0);
  EXPECT_DOUBLE_EQ(v.vy, 0.0);
  EXPECT_DOUBLE_EQ(v.wz, 0.0);

  // Accelerating above deadband must not get stuck at zero
  auto v_up = smoother.smooth(1.05, {0.20, 0.0, 0.30});
  EXPECT_GT(v_up.vx, 0.0);
  EXPECT_GT(v_up.wz, 0.0);
}

TEST(VelocitySmoother, ResetClearsStateAndClockAnchor) {
  auto p = makeBaseParams();
  VelocitySmoother smoother(p);

  double t = 1.00;
  for (int i = 0; i < 6; ++i) {
    smoother.smooth(t, {0.30, 0.0, 0.0});
    t += 0.05;
  }
  ASSERT_NEAR(smoother.lastOutput().vx, 0.30, 1e-9);

  smoother.reset();
  EXPECT_DOUBLE_EQ(smoother.lastOutput().vx, 0.0);
  EXPECT_DOUBLE_EQ(smoother.lastOutput().vy, 0.0);
  EXPECT_DOUBLE_EQ(smoother.lastOutput().wz, 0.0);

  // Next tick at t + 10.0 must use default_dt_s = 0.05 from zero -> 0.05 (not 0.25 from max_dt_s)
  auto v_after = smoother.smooth(t + 10.0, {0.50, 0.0, 0.0});
  EXPECT_NEAR(v_after.vx, 0.05, 1e-9);
}

TEST(VelocitySmoother, NonFiniteInputResetsToZero) {
  auto p = makeBaseParams();
  VelocitySmoother smoother(p);

  smoother.smooth(1.00, {0.5, 0.0, 0.0});
  ASSERT_GT(smoother.lastOutput().vx, 0.0);

  auto v_nan = smoother.smooth(1.05, {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
  EXPECT_DOUBLE_EQ(v_nan.vx, 0.0);
  EXPECT_DOUBLE_EQ(v_nan.vy, 0.0);
  EXPECT_DOUBLE_EQ(v_nan.wz, 0.0);
  EXPECT_DOUBLE_EQ(smoother.lastOutput().vx, 0.0);

  smoother.smooth(1.10, {0.5, 0.0, 0.0});
  auto v_inf = smoother.smooth(1.15, {0.0, 0.0, std::numeric_limits<double>::infinity()});
  EXPECT_DOUBLE_EQ(v_inf.vx, 0.0);
  EXPECT_DOUBLE_EQ(v_inf.wz, 0.0);
  EXPECT_DOUBLE_EQ(smoother.lastOutput().vx, 0.0);
}

TEST(VelocitySmoother, ClosedLoopUsesMeasuredAndFallsBackWhenAbsent) {
  auto p = makeBaseParams();
  p.feedback = FeedbackMode::ClosedLoop;
  VelocitySmoother smoother(p);

  // Start from measured vx = 0.10 -> 0.10 + 1.0 * 0.05 = 0.15
  auto v1 = smoother.smooth(1.00, {0.5, 0.0, 0.0}, Twist2D{0.10, 0.0, 0.0});
  EXPECT_NEAR(v1.vx, 0.15, 1e-9);

  // Without measured, fall back to lastOutput() = 0.15 -> 0.20
  auto v2 = smoother.smooth(1.05, {0.5, 0.0, 0.0}, std::nullopt);
  EXPECT_NEAR(v2.vx, 0.20, 1e-9);
}

TEST(VelocitySmoother, ValidateRejectsInvalidParams) {
  std::string err;
  EXPECT_TRUE(validateParams(makeBaseParams(), err));

  {
    auto p = makeBaseParams();
    p.max_accel.vx = -0.1;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  {
    auto p = makeBaseParams();
    p.max_decel.wz = 0.1;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  {
    auto p = makeBaseParams();
    p.deadband_velocity.vx = -0.01;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  {
    auto p = makeBaseParams();
    p.min_velocity.vx = 0.6;
    p.max_velocity.vx = 0.5;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  {
    auto p = makeBaseParams();
    p.max_dt_s = 0.0;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  {
    auto p = makeBaseParams();
    p.default_dt_s = -0.01;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  // Asymmetric zero accel/decel on the same axis (e.g., max_accel > 0 with max_decel == 0) must be rejected
  {
    auto p = makeBaseParams();
    p.max_accel.vx = 1.0;
    p.max_decel.vx = 0.0;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
  {
    auto p = makeBaseParams();
    p.max_accel.wz = 0.0;
    p.max_decel.wz = -2.0;
    err.clear();
    EXPECT_FALSE(validateParams(p, err));
    EXPECT_FALSE(err.empty());
  }
}
