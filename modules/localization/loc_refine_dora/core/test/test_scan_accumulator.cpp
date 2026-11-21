// Plan 5c Task 2: ScanAccumulator -- frames stacked in the newest base frame using Super-LIO's odom->base.
#include <gtest/gtest.h>
#include "superlio_loc_refine/scan_accumulator.hpp"

using superlio_loc_refine::ScanAccumulator;
using P = std::vector<Eigen::Vector3f>;

static Eigen::Isometry3d at_x(double x) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation().x() = x;
  return T;
}

TEST(ScanAccumulator, static_frames_stack_in_place) {
  ScanAccumulator acc(1.0, 0.05f);
  acc.add(0.0, at_x(0), P{{1, 0, 0}});
  acc.add(0.1, at_x(0), P{{0, 1, 0}});
  acc.add(0.2, at_x(0), P{{1, 0, 0}, {0, 0, 1}});
  const auto c = acc.cloud_in_latest_base();
  EXPECT_EQ(c.size(), 3u);   // the repeated (1,0,0) collapses in the voxel grid
  EXPECT_EQ(acc.size(), 3u);
  EXPECT_NEAR(acc.span_s(), 0.2, 1e-9);
}

TEST(ScanAccumulator, moving_frames_expressed_in_latest) {
  ScanAccumulator acc(1.0, 0.05f);
  acc.add(0.0, at_x(0.0), P{{2, 0, 0}});     // world point (2,0,0)
  acc.add(0.1, at_x(0.5), P{{1.5, 0, 0}});   // same world point seen from x = 0.5
  const auto c = acc.cloud_in_latest_base();
  ASSERT_EQ(c.size(), 1u);
  EXPECT_NEAR(c[0].x(), 1.5, 1e-5);
  EXPECT_NEAR(c[0].y(), 0.0, 1e-5);
}

TEST(ScanAccumulator, drops_frames_older_than_window) {
  ScanAccumulator acc(1.0, 0.05f);
  acc.add(0.0, at_x(0), P{{1, 0, 0}});
  acc.add(0.5, at_x(0), P{{2, 0, 0}});
  acc.add(1.6, at_x(0), P{{3, 0, 0}});
  EXPECT_EQ(acc.size(), 1u);                 // 0.0 and 0.5 are > 1.0 s older than 1.6
  const auto c = acc.cloud_in_latest_base();
  ASSERT_EQ(c.size(), 1u);
  EXPECT_NEAR(c[0].x(), 3.0, 1e-5);
}

TEST(ScanAccumulator, clear_empties) {
  ScanAccumulator acc(1.0, 0.05f);
  acc.add(0.0, at_x(0), P{{1, 0, 0}});
  acc.clear();
  EXPECT_EQ(acc.size(), 0u);
  EXPECT_TRUE(acc.cloud_in_latest_base().empty());
  EXPECT_EQ(acc.span_s(), 0.0);
}
