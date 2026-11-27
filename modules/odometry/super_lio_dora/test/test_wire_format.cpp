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

// --- XYZITRR (FLIO v1, RoboSense rslidar_sdk serializeXyzitrr; Hunter SE plan 1, Task 1.5) ---

namespace {
struct Xp { float x, y, z, i, t; uint16_t ring; };
// rslidar_sdk point_cloud_format.hpp serializeXyzitrr: 40-byte header, 24-byte points
std::vector<char> xyzitrr(uint32_t seq, double stamp, const std::vector<Xp>& pts, uint8_t version = 1,
                          uint16_t stride = 24) {
  std::vector<char> b(40 + pts.size() * 24, 0);
  std::memcpy(b.data(), "FLIO", 4);
  b[4] = static_cast<char>(version); b[5] = 0; b[6] = 1; b[7] = 0x03;
  put<uint16_t>(b, 8, 40); put<uint16_t>(b, 10, stride); put<uint32_t>(b, 12, seq); put<double>(b, 16, stamp);
  put<uint32_t>(b, 24, static_cast<uint32_t>(pts.size())); put<uint32_t>(b, 28, static_cast<uint32_t>(pts.size() * 24));
  b[32] = 3;
  for (size_t k = 0; k < pts.size(); ++k) {
    const size_t o = 40 + k * 24; const auto& p = pts[k];
    put(b, o, p.x); put(b, o + 4, p.y); put(b, o + 8, p.z); put(b, o + 12, p.i); put(b, o + 16, p.t);
    put<uint16_t>(b, o + 20, p.ring);
  }
  return b;
}
}  // namespace

TEST(Xyzitrr, ParseRoundTrip) {
  const std::vector<Xp> in{{1.f, 2.f, 3.f, 40.f, 0.01f, 3}, {4.f, 5.f, 6.f, 50.f, 0.02f, 7}, {7.f, 8.f, 9.f, 60.f, 0.03f, 15}};
  const auto b = xyzitrr(7, 100.5, in);
  double stamp = 0; std::vector<super_lio_dora::XyzitrrPoint> out;
  ASSERT_TRUE(super_lio_dora::parseXyzitrr(b.data(), b.size(), stamp, out));
  EXPECT_DOUBLE_EQ(stamp, 100.5);
  ASSERT_EQ(out.size(), 3u);
  for (size_t k = 0; k < 3; ++k) {
    EXPECT_FLOAT_EQ(out[k].x, in[k].x); EXPECT_FLOAT_EQ(out[k].z, in[k].z); EXPECT_FLOAT_EQ(out[k].intensity, in[k].i);
    EXPECT_FLOAT_EQ(out[k].time, in[k].t); EXPECT_EQ(out[k].ring, in[k].ring);
  }
}

TEST(Xyzitrr, RejectsBadFrames) {
  const std::vector<Xp> in{{1.f, 2.f, 3.f, 4.f, 0.f, 0}};
  double stamp = 0; std::vector<super_lio_dora::XyzitrrPoint> out;
  auto bad_magic = xyzitrr(1, 1.0, in); bad_magic[0] = 'X';
  EXPECT_FALSE(super_lio_dora::parseXyzitrr(bad_magic.data(), bad_magic.size(), stamp, out));
  const auto v2 = xyzitrr(1, 1.0, in, 2);
  EXPECT_FALSE(super_lio_dora::parseXyzitrr(v2.data(), v2.size(), stamp, out));
  const auto stride20 = xyzitrr(1, 1.0, in, 1, 20);
  EXPECT_FALSE(super_lio_dora::parseXyzitrr(stride20.data(), stride20.size(), stamp, out));
  const auto ok = xyzitrr(1, 1.0, in);
  EXPECT_FALSE(super_lio_dora::parseXyzitrr(ok.data(), ok.size() - 1, stamp, out));
  EXPECT_FALSE(super_lio_dora::parseXyzitrr(ok.data(), 20, stamp, out));
  EXPECT_TRUE(super_lio_dora::parseXyzitrr(ok.data(), ok.size(), stamp, out));
}

TEST(Xyzitrr, IsXyzitrrNotMid360) {
  const auto x = xyzitrr(1, 1.0, {{1.f, 2.f, 3.f, 4.f, 0.f, 0}});
  EXPECT_TRUE(super_lio_dora::isXyzitrr(x.data(), x.size()));
  const auto m = mid360(1.0, {pt(1.f, 100)});
  EXPECT_FALSE(super_lio_dora::isXyzitrr(m.data(), m.size()));
  std::vector<char> xyzi(12 + 16, 0); put<double>(xyzi, 0, 1793911214.34);
  EXPECT_FALSE(super_lio_dora::isXyzitrr(xyzi.data(), xyzi.size()));
  EXPECT_FALSE(super_lio_dora::isXyzitrr(x.data(), 3));
}

TEST(Xyzitrr, FiltersAndSorts) {   // Review Focus 2 and 1: shuffled times, a NaN point, a point inside blind
  std::vector<super_lio_dora::XyzitrrPoint> pts;
  const float times[] = {0.05f, 0.01f, 0.09f, 0.02f, 0.10f, 0.00f, 0.07f, 0.03f, 0.08f, 0.04f};
  for (float t : times) pts.push_back({2.f, 1.f, 0.5f, 10.f, t, 1});
  pts.push_back({NAN, 1.f, 0.5f, 10.f, 0.06f, 2});
  pts.push_back({0.1f, 0.f, 0.f, 10.f, 0.065f, 3});          // d^2 = 0.01, inside blind2 0.25
  LI2Sup::LidarData out;
  ASSERT_TRUE(super_lio_dora::xyzitrrToLidarData(200.0, pts, 1, 0.25, 10000.0, out));
  ASSERT_EQ(out.pc->size(), 10u);
  for (size_t k = 1; k < out.pc->size(); ++k) EXPECT_LE(out.pc->points[k - 1].offset_time, out.pc->points[k].offset_time);
  EXPECT_DOUBLE_EQ(out.start_time, 200.0);                    // t0 = 0.00
  EXPECT_NEAR(out.end_time - out.start_time, 0.10, 1e-6);
}

TEST(Xyzitrr, StartTimeIsEarliestPoint) {   // the frame stamp plus the earliest finite point time
  std::vector<super_lio_dora::XyzitrrPoint> pts;
  for (int k = 0; k < 12; ++k) pts.push_back({2.f, 1.f, 0.5f, 10.f, 0.02f + 0.001f * k, 1});
  LI2Sup::LidarData out;
  ASSERT_TRUE(super_lio_dora::xyzitrrToLidarData(50.0, pts, 1, 0.25, 10000.0, out));
  EXPECT_NEAR(out.start_time, 50.02, 1e-6);
  EXPECT_NEAR(out.pc->points.front().offset_time, 0.0, 1e-6);
}

TEST(Xyzitrr, AllFilteredIsFalse) {   // Review Focus 1
  std::vector<super_lio_dora::XyzitrrPoint> pts(12, super_lio_dora::XyzitrrPoint{NAN, NAN, NAN, 0.f, 0.01f, 0});
  LI2Sup::LidarData out;
  EXPECT_FALSE(super_lio_dora::xyzitrrToLidarData(1.0, pts, 1, 0.25, 10000.0, out));
  std::vector<super_lio_dora::XyzitrrPoint> few(5, super_lio_dora::XyzitrrPoint{2.f, 1.f, 0.5f, 1.f, 0.01f, 0});
  EXPECT_FALSE(super_lio_dora::xyzitrrToLidarData(1.0, few, 1, 0.25, 10000.0, out));   // < 10 points
}
