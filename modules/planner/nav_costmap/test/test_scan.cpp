// LaserScan wire format, point cloud -> scan (pointcloud_to_laserscan semantics), scan points, points in a polygon.
#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "cloud_to_scan.h"
#include "footprint.h"
#include "laser_scan.h"

using namespace nav_costmap;

TEST(Scan, RoundTrip) {
  LaserScan s; s.stamp = 1234.5678; s.angle_min = -1.5f; s.angle_increment = 0.25f; s.range_min = 0.15f; s.range_max = 8.0f;
  s.ranges = {1.0f, std::numeric_limits<float>::infinity(), 2.5f};
  const std::string b = serializeScan(s);
  EXPECT_EQ(b.size(), 28u + 3 * 4);
  LaserScan r;
  ASSERT_TRUE(parseScan(reinterpret_cast<const uint8_t*>(b.data()), b.size(), r));
  EXPECT_DOUBLE_EQ(r.stamp, s.stamp); EXPECT_FLOAT_EQ(r.angle_min, -1.5f); EXPECT_FLOAT_EQ(r.angle_increment, 0.25f);
  ASSERT_EQ(r.ranges.size(), 3u); EXPECT_FLOAT_EQ(r.ranges[0], 1.0f); EXPECT_TRUE(std::isinf(r.ranges[1]));
  EXPECT_FALSE(parseScan(reinterpret_cast<const uint8_t*>(b.data()), b.size() - 1, r));  // truncated
}

TEST(Scan, CloudToScanBandAndNearest) {
  ScanParams p;  // Tracer: z 0.10..0.60, range 0.15..8, +-pi, 0.00873 rad
  std::vector<float> c = {
      2.0f, 0.0f, 0.30f, 1.0f,   // ahead, in the band
      1.5f, 0.0f, 0.40f, 1.0f,   // ahead, nearer: wins the bin
      1.0f, 0.0f, 0.05f, 1.0f,   // below the band: ignored
      0.0f, 3.0f, 0.70f, 1.0f,   // above the band: ignored
      0.1f, 0.0f, 0.30f, 1.0f,   // closer than range_min: ignored
  };
  const LaserScan s = cloudToScan(7.0, c.data(), c.size() / 4, p);
  EXPECT_DOUBLE_EQ(s.stamp, 7.0);
  EXPECT_EQ(s.ranges.size(), static_cast<size_t>(std::ceil(2 * M_PI / 0.00873)));
  const size_t ahead = static_cast<size_t>((0.0 - (-M_PI)) / 0.00873);
  EXPECT_FLOAT_EQ(s.ranges[ahead], 1.5f);
  const size_t left = static_cast<size_t>((M_PI / 2 - (-M_PI)) / 0.00873);
  EXPECT_TRUE(std::isinf(s.ranges[left]));
}

TEST(Scan, ScanToPointsAndCountInPolygon) {
  LaserScan s; s.angle_min = 0; s.angle_increment = static_cast<float>(M_PI / 2); s.range_min = 0.15f; s.range_max = 8;
  s.ranges = {0.15f, 0.25f, std::numeric_limits<float>::infinity(), 1.0f};  // +x, +y, -x (none), -y
  const auto pts = scanToPoints(s);
  ASSERT_EQ(pts.size(), 3u);
  EXPECT_NEAR(pts[0][0], 0.15, 1e-6); EXPECT_NEAR(pts[1][1], 0.25, 1e-6); EXPECT_NEAR(pts[2][1], -1.0, 1e-6);
  Footprint zone({{0.19, 0.30}, {0.19, -0.30}, {-0.41, -0.30}, {-0.41, 0.30}});  // Tracer stop zone
  EXPECT_EQ(countInPolygon(s, zone), 2);  // (0.15, 0) and (0, 0.25) are inside, (0, -1) is not
}

TEST(Scan, SelfFilterDropsBodyPoints) {  // Hunter SE 2026-11-29: the rear body edge seen by the front Helios
  ScanParams p;
  const float bx = -0.17f, by = -0.085f;  // 0.02 m behind the footprint's rear edge (-0.15)
  const double a = std::atan2(by, bx);
  std::vector<float> c = {
      bx, by, 0.30f, 1.0f,                                                       // body point
      static_cast<float>(1.0 * std::cos(a)), static_cast<float>(1.0 * std::sin(a)), 0.30f, 1.0f,  // same bearing, 1 m
      -0.40f, 0.05f, 0.30f, 1.0f,                                                // 0.25 m behind the tail: real
  };
  const size_t kb = static_cast<size_t>((a + M_PI) / p.increment);
  const LaserScan none = cloudToScan(1.0, c.data(), c.size() / 4, p);  // no self-filter: the body point wins its bin
  EXPECT_NEAR(none.ranges[kb], std::hypot(bx, by), 1e-5);
  p.self_filter = {{0.72, 0.37}, {0.72, -0.37}, {-0.20, -0.37}, {-0.20, 0.37}};  // footprint grown by 0.05
  const LaserScan s = cloudToScan(1.0, c.data(), c.size() / 4, p);
  EXPECT_NEAR(s.ranges[kb], 1.0, 1e-5);           // the bin keeps the nearest point outside the polygon
  int behind = 0;
  for (const auto& q : scanToPoints(s)) if (std::hypot(q[0] + 0.40, q[1] - 0.05) < 0.01) ++behind;
  EXPECT_EQ(behind, 1);                           // outside the polygon: kept
  p.self_filter = {{0.0, 0.0}, {1.0, 0.0}};       // fewer than 3 vertices: no filter
  EXPECT_NEAR(cloudToScan(1.0, c.data(), c.size() / 4, p).ranges[kb], std::hypot(bx, by), 1e-5);
}
