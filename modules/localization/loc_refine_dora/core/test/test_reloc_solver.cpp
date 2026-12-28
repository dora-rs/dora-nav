// Plan 5c Task 1: RelocSolver on synthetic rooms. A wrong acceptance is the failure that matters most (spec anti-goal).
#include <gtest/gtest.h>
#include <cstdio>
#include "scene.hpp"
#include "superlio_loc_refine/reloc_solver.hpp"

using superlio_loc_refine::RelocParams;
using superlio_loc_refine::RelocResult;
using superlio_loc_refine::RelocSolver;

static double wrap_deg(double d) { return std::remainder(d, 360.0); }

TEST(RelocSolver, recovers_pose_in_asymmetric_room) {
  const auto map = scene::asymmetric_room();
  RelocSolver solver(map, RelocParams{});
  const double poses[][3] = {{2.0, 2.5, 0}, {4.0, 1.5, 90}, {6.0, 2.0, 170}, {3.0, 3.8, -45}, {1.2, 3.0, -120}};
  for (const auto& p : poses) {
    const RelocResult r = solver.solve(scene::scan_from(map, scene::pose2d(p[0], p[1], p[2])));
    std::printf("pose (%.1f, %.1f, %.0f): %s x %.3f y %.3f yaw %.2f inliers %d overlap %.2f second %.2f %.0f ms\n",
                p[0], p[1], p[2], r.reason.c_str(), r.x, r.y, r.yaw * 180 / M_PI, r.inliers, r.overlap,
                r.second_overlap, r.ms);
    EXPECT_TRUE(r.accepted) << r.reason;
    EXPECT_LT(std::hypot(r.x - p[0], r.y - p[1]), 0.03);
    EXPECT_LT(std::abs(wrap_deg(r.yaw * 180 / M_PI - p[2])), 1.0);
  }
}

TEST(RelocSolver, symmetric_room_rejected) {
  // Distinctive corners and boxes support coarse matching. Adding the half-turn
  // about (4, 2.5) preserves two equally valid poses, so the ambiguity gate must
  // reject after coarse matching succeeds. A bare room may reject earlier.
  const auto half = scene::asymmetric_room();
  auto map = half;
  map.reserve(2 * half.size());
  for (const auto& point : half) map.emplace_back(8.0f - point.x(), 5.0f - point.y(), point.z());
  const RelocParams params;
  RelocSolver solver(map, params);
  for (unsigned seed : {7u, 11u, 19u}) {
    SCOPED_TRACE(seed);
    const RelocResult r = solver.solve(scene::scan_from(map, scene::pose2d(2.0, 1.5, 30), 10.0, 0.6, 0.01, seed));
    std::printf("symmetric seed %u: %s inliers %d overlap %.2f second %.2f\n",
                seed, r.reason.c_str(), r.inliers, r.overlap, r.second_overlap);
    ASSERT_GE(r.inliers, params.min_inliers) << r.reason;
    ASSERT_GE(r.overlap, params.min_overlap) << r.reason;
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, "ambiguous");
    EXPECT_GE(r.second_overlap, r.overlap - params.ambiguity_margin);
  }
}

TEST(RelocSolver, feature_poor_symmetric_room_is_not_accepted) {
  const auto map = scene::symmetric_room();
  RelocSolver solver(map, RelocParams{});
  const RelocResult r = solver.solve(scene::scan_from(map, scene::pose2d(2.0, 1.5, 30)));
  // Low-feature geometry can fail coarse matching or the ambiguity gate. Either
  // route must reject; the separate test above requires the ambiguity route.
  EXPECT_FALSE(r.accepted);
}

TEST(RelocSolver, random_cloud_rejected) {
  RelocSolver solver(scene::asymmetric_room(), RelocParams{});
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> u(-4, 4), uz(0, 2.5f);
  scene::Pts scan;
  for (int i = 0; i < 2000; ++i) scan.emplace_back(u(rng), u(rng), uz(rng));
  const RelocResult r = solver.solve(scan);
  std::printf("random: %s\n", r.reason.c_str());
  EXPECT_FALSE(r.accepted);
}

TEST(RelocSolver, floor_only_rejected) {
  RelocSolver solver(scene::asymmetric_room(), RelocParams{});
  scene::Pts scan;
  scene::floor_rect(scan, -2, -2, 2, 2);
  const RelocResult r = solver.solve(scan);
  std::printf("floor only: %s\n", r.reason.c_str());
  EXPECT_FALSE(r.accepted);
}

TEST(RelocSolver, tilted_solution_rejected) {
  const auto map = scene::asymmetric_room();
  RelocSolver solver(map, RelocParams{});
  auto scan = scene::scan_from(map, scene::pose2d(3.0, 2.5, 20));
  const Eigen::Matrix3f R = Eigen::AngleAxisf(float(10 * M_PI / 180), Eigen::Vector3f::UnitX()).toRotationMatrix();
  for (auto& p : scan) p = R * p;
  const RelocResult r = solver.solve(scan);
  std::printf("tilted: %s roll %.1f pitch %.1f\n", r.reason.c_str(), r.roll * 180 / M_PI, r.pitch * 180 / M_PI);
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.reason, "tilted");
}

TEST(RelocSolver, too_few_points_rejected) {
  const auto map = scene::asymmetric_room();
  RelocSolver solver(map, RelocParams{});
  auto scan = scene::scan_from(map, scene::pose2d(3.0, 2.5, 0));
  scan.resize(50);
  const RelocResult r = solver.solve(scan);
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.reason, "few_points");
}

// ---- final review I2 ----
// (a) no map/scan points in the height band -> the ambiguity search cannot run -> must reject, not skip it
TEST(RelocSolver, map_without_height_band_rejected) {
  auto map = scene::asymmetric_room();
  for (auto& p : map) p.z() += 3.0f;                       // e.g. a map whose floor is not at z ~ 0
  RelocSolver solver(map, RelocParams{});
  const RelocResult r = solver.solve(scene::scan_from(map, scene::pose2d(3.0, 2.5, 20)));
  std::printf("no band: %s\n", r.reason.c_str());
  EXPECT_FALSE(r.accepted);
}

TEST(RelocSolver, scan_without_height_band_rejected) {
  const auto map = scene::asymmetric_room();
  RelocSolver solver(map, RelocParams{});
  scene::Pts scan;
  for (const auto& p : scene::scan_from(map, scene::pose2d(3.0, 2.5, 20), 10.0, 1.0)) if (p.z() > 2.05f) scan.push_back(p);
  const RelocResult r = solver.solve(scan);
  std::printf("scan above band: %s (%zu pts)\n", r.reason.c_str(), scan.size());
  EXPECT_FALSE(r.accepted);
}

// (b) ambiguity candidates must be clearly away from the solution and from each other, so near-duplicates of the
// solution cannot use up the alt_candidates slots
TEST(RelocSolver, global_peaks_are_well_separated) {
  const auto map = scene::asymmetric_room();
  RelocParams p;
  RelocSolver solver(map, p);
  const double x = 3.0, y = 2.5, yaw = 20 * M_PI / 180;
  const auto peaks = solver.global_peaks(scene::scan_from(map, scene::pose2d(3.0, 2.5, 20)), x, y, yaw);
  ASSERT_FALSE(peaks.empty());
  auto apart = [&](double ax, double ay, double ayaw, double bx, double by, double byaw) {
    return std::hypot(ax - bx, ay - by) >= p.peak_sep_m - 1e-9 ||
           std::abs(std::remainder(ayaw - byaw, 2 * M_PI)) >= p.peak_sep_deg * M_PI / 180 - 1e-9;
  };
  for (size_t i = 0; i < peaks.size(); ++i) {
    EXPECT_TRUE(apart(peaks[i].x(), peaks[i].y(), peaks[i].z(), x, y, yaw)) << i;
    for (size_t j = 0; j < i; ++j)
      EXPECT_TRUE(apart(peaks[i].x(), peaks[i].y(), peaks[i].z(), peaks[j].x(), peaks[j].y(), peaks[j].z())) << i << j;
  }
}
