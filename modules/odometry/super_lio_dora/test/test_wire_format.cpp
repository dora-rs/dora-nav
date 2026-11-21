// super_lio_dora wire formats: DORA_NAV MID360 point cloud / IMU JSON in, odom JSON / XYZI out.
#include <gtest/gtest.h>

#include <cstring>
#include <nlohmann/json.hpp>
#include <vector>

#include "wire_format.h"

using super_lio_dora::Mid360Point;

namespace {
template <typename T>
void put(std::vector<char>& b, size_t off, T v) { std::memcpy(b.data() + off, &v, sizeof(T)); }

// DORA_NAV serializeMid360 layout: [u32 seq][4 pad][f64 stamp][u8 lidar_id][3 pad] + N x 24 bytes
std::vector<char> mid360(double stamp, const std::vector<Mid360Point>& pts) {
  std::vector<char> b(20 + pts.size() * 24, 0);
  put<uint32_t>(b, 0, 7); put<double>(b, 8, stamp); b[16] = 1;
  for (size_t i = 0; i < pts.size(); ++i) {
    size_t o = 20 + i * 24; const auto& p = pts[i];
    put(b, o, p.x); put(b, o + 4, p.y); put(b, o + 8, p.z); put(b, o + 12, p.intensity);
    put(b, o + 16, p.offset_ns); b[o + 20] = static_cast<char>(p.tag); b[o + 21] = static_cast<char>(p.line);
  }
  return b;
}
Mid360Point pt(float x, uint32_t ns, uint8_t tag = 0x00) { return {x, 0.5f, 0.2f, 10.f, ns, tag, 2}; }
}  // namespace

TEST(Mid360Parse, RoundTrip) {
  std::vector<Mid360Point> in{pt(1.f, 100, 0x10), pt(2.f, 200, 0x20), pt(3.f, 300, 0x00)};
  auto b = mid360(1793911214.34, in);
  double stamp = 0; std::vector<Mid360Point> out;
  ASSERT_TRUE(super_lio_dora::parseMid360(b.data(), b.size(), stamp, out));
  EXPECT_DOUBLE_EQ(stamp, 1793911214.34);
  ASSERT_EQ(out.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(out[i].x, in[i].x); EXPECT_FLOAT_EQ(out[i].y, in[i].y); EXPECT_FLOAT_EQ(out[i].z, in[i].z);
    EXPECT_FLOAT_EQ(out[i].intensity, in[i].intensity); EXPECT_EQ(out[i].offset_ns, in[i].offset_ns);
    EXPECT_EQ(out[i].tag, in[i].tag); EXPECT_EQ(out[i].line, in[i].line);
  }
}

TEST(Mid360Parse, RejectsTruncated) {
  auto b = mid360(1.0, {pt(1.f, 1), pt(2.f, 2), pt(3.f, 3)});
  double stamp = 0; std::vector<Mid360Point> out;
  EXPECT_FALSE(super_lio_dora::parseMid360(b.data(), b.size() - 1, stamp, out));
  EXPECT_FALSE(super_lio_dora::parseMid360(b.data(), 19, stamp, out));
}

TEST(ToLidarData, MirrorsLivoxHandler) {
  // 12 points: index 3 has tag 0x20 (dropped), index 5 is 0.3 m away (inside blind 0.5 -> dropped) -> 10 kept
  std::vector<Mid360Point> in;
  for (uint32_t i = 0; i < 12; ++i) in.push_back(pt(1.f + i, 1000000u * (i + 1)));
  in[3].tag = 0x20; in[5].x = 0.3f; in[5].y = 0.f; in[5].z = 0.f;
  LI2Sup::LidarData d;
  ASSERT_TRUE(super_lio_dora::toLidarData(100.0, in, 1, 0.25, 3600.0, d));
  ASSERT_EQ(d.pc->size(), 10u);
  EXPECT_DOUBLE_EQ(d.start_time, 100.0);
  EXPECT_DOUBLE_EQ(d.end_time, 100.0 + 12000000u * 1e-9);   // last kept point is index 11
  EXPECT_DOUBLE_EQ(d.pc->points.back().offset_time, 12000000u * 1e-9);
  EXPECT_FLOAT_EQ(d.pc->points.front().intensity, 10.f);
}

TEST(ToLidarData, DropsTinyFrames) {
  std::vector<Mid360Point> in;
  for (uint32_t i = 0; i < 9; ++i) in.push_back(pt(1.f + i, i));
  LI2Sup::LidarData d;
  EXPECT_FALSE(super_lio_dora::toLidarData(1.0, in, 1, 0.25, 3600.0, d));
}

TEST(ToLidarData, FilterRateDecimates) {
  std::vector<Mid360Point> in;
  for (uint32_t i = 0; i < 20; ++i) in.push_back(pt(1.f + i, i));
  LI2Sup::LidarData d;
  ASSERT_TRUE(super_lio_dora::toLidarData(1.0, in, 3, 0.25, 3600.0, d));
  ASSERT_EQ(d.pc->size(), 7u);                                   // indices 0, 3, ..., 18
  EXPECT_FLOAT_EQ(d.pc->points[1].x, 4.f);
  EXPECT_FLOAT_EQ(d.pc->points.back().x, 19.f);
}

TEST(ImuJson, ParsesRawG) {
  const std::string j = R"({"header":{"timestamp":1.5},"linear_acceleration":{"x":0.01,"y":-0.02,"z":0.99},)"
                        R"("angular_velocity":{"x":0.1,"y":0,"z":-0.1}})";
  LI2Sup::IMUData d;
  ASSERT_TRUE(super_lio_dora::parseImuJson(j.data(), j.size(), d));
  EXPECT_DOUBLE_EQ(d.secs, 1.5);
  EXPECT_FLOAT_EQ(d.acc.z(), 0.99f);                             // unit g, passed through untouched (BASIC::V3 is float, as upstream)
  EXPECT_FLOAT_EQ(d.gyr.x(), 0.1f);
  EXPECT_FALSE(super_lio_dora::parseImuJson("{bad", 4, d));
}

TEST(OdomJson, HasDoraNavShape) {
  auto s = super_lio_dora::odomToJson(2.5, 3, Eigen::Vector3d(1, 2, 3), Eigen::Quaterniond::Identity(),
                                      Eigen::Vector3d(0.1, 0, 0), Eigen::Vector3d(0, 0, 0.2), "odom", "base_footprint");
  auto j = nlohmann::json::parse(s);
  EXPECT_DOUBLE_EQ(j["header"]["timestamp"].get<double>(), 2.5);
  EXPECT_EQ(j["header"]["seq"].get<uint32_t>(), 3u);
  EXPECT_EQ(j["header"]["frame_id"], "odom");
  EXPECT_EQ(j["header"]["child_frame_id"], "base_footprint");
  EXPECT_DOUBLE_EQ(j["pose"]["position"]["x"].get<double>(), 1.0);
  EXPECT_DOUBLE_EQ(j["pose"]["orientation"]["w"].get<double>(), 1.0);
  EXPECT_DOUBLE_EQ(j["twist"]["linear"]["x"].get<double>(), 0.1);
  EXPECT_DOUBLE_EQ(j["twist"]["angular"]["z"].get<double>(), 0.2);
}

TEST(Xyzi, LayoutMatchesDoraNav) {
  BASIC::CloudPtr pc(new BASIC::PointCloudType());
  pcl::PointXYZI a; a.x = 1; a.y = 2; a.z = 3; a.intensity = 4; pc->push_back(a); pc->push_back(a);
  auto b = super_lio_dora::cloudToXyzi(9.25, pc);
  ASSERT_EQ(b.size(), 12u + 2 * 16);
  double stamp; uint32_t n; float v[4];
  std::memcpy(&stamp, b.data(), 8); std::memcpy(&n, b.data() + 8, 4); std::memcpy(v, b.data() + 12 + 16, 16);
  EXPECT_DOUBLE_EQ(stamp, 9.25); EXPECT_EQ(n, 2u);
  EXPECT_FLOAT_EQ(v[0], 1); EXPECT_FLOAT_EQ(v[3], 4);
}

TEST(Mid360Parse, RejectsXyziLookalike) {   // review I3: XYZI (12 + 16N) with N = 2 has (len - 20) % 24 == 0
  std::vector<char> b(12 + 2 * 16, 0);
  put<double>(b, 0, 1793911214.34); put<uint32_t>(b, 8, 2);
  put<float>(b, 12, 1.f); put<float>(b, 28, 2.f);
  double stamp = 0; std::vector<Mid360Point> out;
  EXPECT_FALSE(super_lio_dora::parseMid360(b.data(), b.size(), stamp, out));
}
