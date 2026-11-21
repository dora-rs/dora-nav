// HdlSignals (Plan 7 M3 task 6): hdl_localization's per-scan status / fitness / UKF std -> LocTrust's mcl_3dl-style
// inputs (status, match ratio, pose std).
#include <gtest/gtest.h>

#include <cmath>

#include "hdl_signals.h"

using loc_trust_dora::HdlSignalParams;
using loc_trust_dora::HdlSignals;

TEST(HdlSignals, CorrectedLowFitnessIsMatch) {
  HdlSignals s;
  for (int k = 0; k < 10; ++k) s.on_hdl_pose(0.1 * k, "CORRECTED", 0.01, 0.4, 4.0);
  EXPECT_EQ(s.mcl_status(), 0);
  EXPECT_DOUBLE_EQ(s.match_ratio(), 1.0);
  EXPECT_DOUBLE_EQ(s.std_xy(), 0.4);
  EXPECT_NEAR(s.std_yaw_rad(), 4.0 * M_PI / 180.0, 1e-12);
}

TEST(HdlSignals, HighFitnessLowersRatio) {   // 3 of the last 10 frames above max_fitness (0.05)
  HdlSignals s;
  for (int k = 0; k < 10; ++k) s.on_hdl_pose(0.1 * k, "CORRECTED", k % 3 == 0 && k > 0 ? 0.2 : 0.01, 0.4, 4.0);
  EXPECT_DOUBLE_EQ(s.match_ratio(), 0.7);
  EXPECT_EQ(s.mcl_status(), 0);
}

TEST(HdlSignals, WindowSlides) {
  HdlSignals s;
  for (int k = 0; k < 10; ++k) s.on_hdl_pose(0.1 * k, "CORRECTED", 0.2, 0.4, 4.0);
  for (int k = 10; k < 20; ++k) s.on_hdl_pose(0.1 * k, "CORRECTED", 0.01, 0.4, 4.0);
  EXPECT_DOUBLE_EQ(s.match_ratio(), 1.0);
}

TEST(HdlSignals, MissingFitnessCountsAsBad) {
  HdlSignals s;
  s.on_hdl_pose(0.0, "CORRECTED", 0.01, 0.4, 4.0);
  s.on_hdl_pose(0.1, "CORRECTED", std::nullopt, 0.4, 4.0);
  EXPECT_DOUBLE_EQ(s.match_ratio(), 0.5);
}

TEST(HdlSignals, NotCorrectedIsMclStatus2) {
  HdlSignals s;
  s.on_hdl_pose(0.0, "CORRECTED", 0.01, 0.4, 4.0);
  s.on_hdl_pose(0.1, "SKIP_FITNESS", 7.0, 0.4, 4.0);
  EXPECT_EQ(s.mcl_status(), 2);
  EXPECT_DOUBLE_EQ(s.match_ratio(), 0.5);
}

TEST(HdlSignals, MaxFitnessFromParams) {
  HdlSignalParams p; p.max_fitness = 0.3; HdlSignals s(p);
  s.on_hdl_pose(0.0, "CORRECTED", 0.2, 0.4, 4.0);
  EXPECT_DOUBLE_EQ(s.match_ratio(), 1.0);
}
