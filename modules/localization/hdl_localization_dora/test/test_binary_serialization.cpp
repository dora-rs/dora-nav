// hdl_localization_dora point cloud wire formats: XYZI (12 + 16N) and, Plan 7 M5, the livox driver's MID360 format
// (20-byte header + 24 B/point) -- the live driver emits one format, and super_lio_dora needs MID360.
#include <array>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../src/binary_serialization.h"

namespace {
template <typename T> void put(std::string& b, T v) { b.append(reinterpret_cast<const char*>(&v), sizeof v); }
// MID360: u32 seq, 4 x 0, f64 stamp, u8 lidar_id, 3 x 0; per point f32 x y z intensity, u32 offset_ns, u8 tag, u8 line, 2 x 0
std::string mid360(double stamp, const std::vector<std::array<float, 4>>& pts) {
  std::string b;
  put<uint32_t>(b, 7); put<uint32_t>(b, 0); put<double>(b, stamp); put<uint8_t>(b, 1); b.append(3, '\0');
  uint32_t off = 0;
  for (const auto& p : pts) {
    for (float v : p) put<float>(b, v);
    put<uint32_t>(b, off += 1000); put<uint8_t>(b, 0x10); put<uint8_t>(b, 2); b.append(2, '\0');
  }
  return b;
}
}  // namespace

TEST(BinarySerialization, ParsesMid360) {
  const std::string b = mid360(1234.5, {{1.f, 2.f, 3.f, 40.f}, {-1.f, 0.5f, 0.25f, 7.f}, {10.f, -2.f, 1.f, 0.f}});
  ASSERT_EQ(b.size(), 20u + 3 * 24);
  double t = 0;
  auto c = hdl_localization::mid360ToPointCloud(b.data(), b.size(), t);
  ASSERT_TRUE(c);
  EXPECT_DOUBLE_EQ(t, 1234.5);
  ASSERT_EQ(c->size(), 3u);
  EXPECT_FLOAT_EQ(c->points[0].x, 1.f); EXPECT_FLOAT_EQ(c->points[0].z, 3.f); EXPECT_FLOAT_EQ(c->points[0].intensity, 40.f);
  EXPECT_FLOAT_EQ(c->points[1].y, 0.5f); EXPECT_FLOAT_EQ(c->points[2].x, 10.f);
}

TEST(BinarySerialization, RejectsMalformedMid360) {
  std::string b = mid360(1.0, {{1.f, 2.f, 3.f, 4.f}});
  double t = 0;
  EXPECT_FALSE(hdl_localization::mid360ToPointCloud(b.data(), b.size() - 1, t));  // not 20 + 24N
  std::string pad = b; pad[5] = 1;                                                  // header padding must be zero
  EXPECT_FALSE(hdl_localization::mid360ToPointCloud(pad.data(), pad.size(), t));
  std::string pad2 = b; pad2[18] = 1;
  EXPECT_FALSE(hdl_localization::mid360ToPointCloud(pad2.data(), pad2.size(), t));
  EXPECT_FALSE(hdl_localization::mid360ToPointCloud(b.data(), 10, t));
}

TEST(BinarySerialization, XyziStillParses) {
  std::string b; put<double>(b, 5.0); put<uint32_t>(b, 1); for (float v : {1.f, 2.f, 3.f, 4.f}) put<float>(b, v);
  double t = 0;
  auto c = hdl_localization::binaryToPointCloud(b.data(), b.size(), t);
  ASSERT_TRUE(c); EXPECT_DOUBLE_EQ(t, 5.0); EXPECT_EQ(c->size(), 1u);
}

// Review M14: non-finite points are dropped (the cloud then really is dense); a NaN / infinite / negative stamp is
// rejected (casting it to the u64 PCL stamp is undefined behaviour).
TEST(BinarySerialization, Mid360DropsNonFinitePointsAndRejectsBadStamp) {
  const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
  const std::string b = mid360(5.0, {{1.f, 2.f, 3.f, 4.f}, {nan, 0.f, 0.f, 1.f}, {0.f, inf, 0.f, 1.f}, {4.f, 5.f, 6.f, 7.f}});
  double t = 0;
  auto c = hdl_localization::mid360ToPointCloud(b.data(), b.size(), t);
  ASSERT_TRUE(c);
  ASSERT_EQ(c->size(), 2u);
  EXPECT_EQ(c->width, 2u); EXPECT_TRUE(c->is_dense);
  EXPECT_FLOAT_EQ(c->points[1].x, 4.f);
  for (double bad : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -1.0}) {
    const std::string s = mid360(bad, {{1.f, 2.f, 3.f, 4.f}});
    EXPECT_FALSE(hdl_localization::mid360ToPointCloud(s.data(), s.size(), t)) << bad;
  }
}
