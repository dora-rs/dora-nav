#include "ourrosbag/bag_reader.hpp"
#include "ourrosbag/config.hpp"
#include "ourrosbag/msg_decoder.hpp"
#include "ourrosbag/player.hpp"
#include "ourrosbag/recorder.hpp"
#include "ourrosbag/stats.hpp"
#include "ourrosbag/wire_serializer.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#ifdef OURROSBAG_HAVE_ZSTD
#include <zstd.h>
#endif

#ifdef OURROSBAG_HAVE_BZ2
#include <bzlib.h>
#endif

namespace fs = std::filesystem;

namespace {

int g_failures = 0;

void check(bool cond, const char* expr, const char* file, int line) {
  if (!cond) {
    std::cerr << "FAIL " << file << ":" << line << " -> " << expr << "\n";
    ++g_failures;
  }
}

#define CHECK(expr) check(static_cast<bool>(expr), #expr, __FILE__, __LINE__)
#define CHECK_NEAR(a, b, eps) check(std::fabs((a) - (b)) <= (eps), #a " ~= " #b, __FILE__, __LINE__)

struct TempDir {
  fs::path path;
  explicit TempDir(const std::string& name) {
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    path = fs::temp_directory_path() / ("ourrosbag_test_" + name + "_" + std::to_string(now));
    fs::create_directories(path);
  }
  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

// ── Binary helpers for synthetic ROS1 .bag and ROS2 .mcap test fixtures ─────

template <typename T>
void pushPod(std::vector<uint8_t>& buf, const T& val) {
  const size_t off = buf.size();
  buf.resize(off + sizeof(T));
  std::memcpy(buf.data() + off, &val, sizeof(T));
}

void pushBytes(std::vector<uint8_t>& buf, const void* ptr, size_t n) {
  const auto* p = static_cast<const uint8_t*>(ptr);
  buf.insert(buf.end(), p, p + n);
}

void pushRos1String(std::vector<uint8_t>& buf, const std::string& s) {
  pushPod(buf, static_cast<uint32_t>(s.size()));
  pushBytes(buf, s.data(), s.size());
}

void pushRos1Field(std::vector<uint8_t>& hdr, const std::string& k, const void* v, size_t vlen) {
  const uint32_t flen = static_cast<uint32_t>(k.size() + 1 + vlen);
  pushPod(hdr, flen);
  pushBytes(hdr, k.data(), k.size());
  hdr.push_back(static_cast<uint8_t>('='));
  pushBytes(hdr, v, vlen);
}

void pushRos1FieldStr(std::vector<uint8_t>& hdr, const std::string& k, const std::string& v) {
  pushRos1Field(hdr, k, v.data(), v.size());
}

void pushRos1Record(std::vector<uint8_t>& bag, const std::vector<uint8_t>& hdr, const std::vector<uint8_t>& data) {
  pushPod(bag, static_cast<uint32_t>(hdr.size()));
  pushBytes(bag, hdr.data(), hdr.size());
  pushPod(bag, static_cast<uint32_t>(data.size()));
  pushBytes(bag, data.data(), data.size());
}

std::vector<uint8_t> makeRos1Header(uint32_t seq, uint32_t sec, uint32_t nsec, const std::string& frame) {
  std::vector<uint8_t> b;
  pushPod(b, seq);
  pushPod(b, sec);
  pushPod(b, nsec);
  pushRos1String(b, frame);
  return b;
}

std::vector<uint8_t> makeRos1Imu(uint32_t sec, uint32_t nsec, double az) {
  auto b = makeRos1Header(1, sec, nsec, "imu_link");
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 1.0);
  for (int i = 0; i < 9; ++i) pushPod(b, 0.0);
  pushPod(b, 0.1); pushPod(b, 0.2); pushPod(b, 0.3);
  for (int i = 0; i < 9; ++i) pushPod(b, 0.0);
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, az);
  for (int i = 0; i < 9; ++i) pushPod(b, 0.0);
  return b;
}

std::vector<uint8_t> makeRos1PointCloud2(uint32_t sec, uint32_t nsec) {
  auto b = makeRos1Header(1, sec, nsec, "lidar_link");
  pushPod(b, static_cast<uint32_t>(1));
  pushPod(b, static_cast<uint32_t>(2));
  pushPod(b, static_cast<uint32_t>(6));
  auto addField = [&](const std::string& name, uint32_t offset, uint8_t dtype) {
    pushRos1String(b, name);
    pushPod(b, offset);
    b.push_back(dtype);
    pushPod(b, static_cast<uint32_t>(1));
  };
  addField("x", 0, 7);
  addField("y", 4, 7);
  addField("z", 8, 7);
  addField("intensity", 12, 7);
  addField("time", 16, 7);
  addField("ring", 20, 4);
  b.push_back(0);
  pushPod(b, static_cast<uint32_t>(24));
  pushPod(b, static_cast<uint32_t>(48));
  std::vector<uint8_t> pts(48, 0);
  auto writePt = [&](size_t idx, float x, float y, float z, float inten, float rel_t, uint16_t ring) {
    const size_t base = idx * 24;
    std::memcpy(pts.data() + base + 0, &x, 4);
    std::memcpy(pts.data() + base + 4, &y, 4);
    std::memcpy(pts.data() + base + 8, &z, 4);
    std::memcpy(pts.data() + base + 12, &inten, 4);
    std::memcpy(pts.data() + base + 16, &rel_t, 4);
    std::memcpy(pts.data() + base + 20, &ring, 2);
  };
  writePt(0, 1.0F, 2.0F, 3.0F, 42.0F, 0.001F, 3);
  writePt(1, -1.5F, 0.5F, 0.25F, 99.0F, 0.005F, 7);
  pushPod(b, static_cast<uint32_t>(pts.size()));
  pushBytes(b, pts.data(), pts.size());
  b.push_back(1);
  return b;
}

std::vector<uint8_t> makeRos1LaserScan(uint32_t sec, uint32_t nsec) {
  auto b = makeRos1Header(1, sec, nsec, "laser");
  pushPod(b, -1.5F);   // angle_min
  pushPod(b, 1.5F);    // angle_max
  pushPod(b, 0.5F);    // angle_increment
  pushPod(b, 0.001F);  // time_increment
  pushPod(b, 0.1F);    // scan_time
  pushPod(b, 0.15F);   // range_min
  pushPod(b, 12.0F);   // range_max
  pushPod(b, static_cast<uint32_t>(3));
  pushPod(b, 1.0F); pushPod(b, 2.5F); pushPod(b, 4.0F);
  pushPod(b, static_cast<uint32_t>(0));
  return b;
}

std::vector<uint8_t> makeRos1ConnectionRecord(uint32_t conn_id, const std::string& topic, const std::string& type) {
  std::vector<uint8_t> hdr, data, rec;
  uint8_t op = 0x07;
  pushRos1Field(hdr, "op", &op, 1);
  pushRos1Field(hdr, "conn", &conn_id, 4);
  pushRos1FieldStr(hdr, "topic", topic);
  pushRos1FieldStr(data, "topic", topic);
  pushRos1FieldStr(data, "type", type);
  pushRos1Record(rec, hdr, data);
  return rec;
}

// Writes an indexed multi-chunk ROS1 .bag with BAG_HEADER.index_pos pointing to tail connections.
std::string writeIndexedRos1Bag(const fs::path& dir, bool use_bz2 = false) {
  const fs::path bag_path = dir / (use_bz2 ? "test_bz2.bag" : "test_idx.bag");
  std::vector<uint8_t> bag;
  const char magic[] = "#ROSBAG V2.0\n";
  pushBytes(bag, magic, 13);

  // Placeholder BAG_HEADER (record offset = 13)
  const size_t bh_offset = bag.size();
  auto makeBagHeaderRec = [](uint64_t index_pos, uint32_t conn_cnt, uint32_t chunk_cnt) {
    std::vector<uint8_t> hdr, data, rec;
    uint8_t op = 0x03;
    pushRos1Field(hdr, "op", &op, 1);
    pushRos1Field(hdr, "index_pos", &index_pos, 8);
    pushRos1Field(hdr, "conn_count", &conn_cnt, 4);
    pushRos1Field(hdr, "chunk_count", &chunk_cnt, 4);
    data.resize(64, ' ');
    pushRos1Record(rec, hdr, data);
    return rec;
  };
  {
    auto bh = makeBagHeaderRec(0, 4, 2);
    pushBytes(bag, bh.data(), bh.size());
  }

  auto makeChunk = [&](const std::vector<uint8_t>& body) {
    std::vector<uint8_t> chdr, rec;
    uint8_t op = 0x05;
    uint32_t usize = static_cast<uint32_t>(body.size());
    pushRos1Field(chdr, "op", &op, 1);
    pushRos1Field(chdr, "size", &usize, 4);
    if (use_bz2) {
#ifdef OURROSBAG_HAVE_BZ2
      std::vector<uint8_t> comp(body.size() + 1024);
      unsigned int clen = static_cast<unsigned int>(comp.size());
      BZ2_bzBuffToBuffCompress(reinterpret_cast<char*>(comp.data()), &clen,
                               const_cast<char*>(reinterpret_cast<const char*>(body.data())),
                               static_cast<unsigned int>(body.size()), 1, 0, 0);
      comp.resize(clen);
      pushRos1FieldStr(chdr, "compression", "bz2");
      pushRos1Record(rec, chdr, comp);
      return rec;
#endif
    }
    pushRos1FieldStr(chdr, "compression", "none");
    pushRos1Record(rec, chdr, body);
    return rec;
  };

  // Chunk 1: connections + /imu (t=1.0) + /unknown (t=1.5)
  {
    std::vector<uint8_t> body;
    auto c0 = makeRos1ConnectionRecord(0, "/imu", "sensor_msgs/Imu");
    auto c1 = makeRos1ConnectionRecord(1, "/lidar", "sensor_msgs/PointCloud2");
    auto c2 = makeRos1ConnectionRecord(2, "/scan", "sensor_msgs/LaserScan");
    auto c3 = makeRos1ConnectionRecord(3, "/meta", "custom/Unknown");
    pushBytes(body, c0.data(), c0.size());
    pushBytes(body, c1.data(), c1.size());
    pushBytes(body, c2.data(), c2.size());
    pushBytes(body, c3.data(), c3.size());

    {
      std::vector<uint8_t> mhdr;
      uint8_t op = 0x02; uint32_t conn = 0; uint32_t tp[2] = {1, 0};
      pushRos1Field(mhdr, "op", &op, 1);
      pushRos1Field(mhdr, "conn", &conn, 4);
      pushRos1Field(mhdr, "time", tp, 8);
      pushRos1Record(body, mhdr, makeRos1Imu(1, 0, 9.80665));
    }
    {
      std::vector<uint8_t> mhdr, mdata = {0xAA, 0xBB};
      uint8_t op = 0x02; uint32_t conn = 3; uint32_t tp[2] = {1, 500000000};
      pushRos1Field(mhdr, "op", &op, 1);
      pushRos1Field(mhdr, "conn", &conn, 4);
      pushRos1Field(mhdr, "time", tp, 8);
      pushRos1Record(body, mhdr, mdata);
    }
    auto ch = makeChunk(body);
    pushBytes(bag, ch.data(), ch.size());
  }

  // Chunk 2: /lidar (t=2.0) + /scan (t=2.5)
  {
    std::vector<uint8_t> body;
    {
      std::vector<uint8_t> mhdr;
      uint8_t op = 0x02; uint32_t conn = 1; uint32_t tp[2] = {2, 0};
      pushRos1Field(mhdr, "op", &op, 1);
      pushRos1Field(mhdr, "conn", &conn, 4);
      pushRos1Field(mhdr, "time", tp, 8);
      pushRos1Record(body, mhdr, makeRos1PointCloud2(2, 0));
    }
    {
      std::vector<uint8_t> mhdr;
      uint8_t op = 0x02; uint32_t conn = 2; uint32_t tp[2] = {2, 500000000};
      pushRos1Field(mhdr, "op", &op, 1);
      pushRos1Field(mhdr, "conn", &conn, 4);
      pushRos1Field(mhdr, "time", tp, 8);
      pushRos1Record(body, mhdr, makeRos1LaserScan(2, 500000000));
    }
    auto ch = makeChunk(body);
    pushBytes(bag, ch.data(), ch.size());
  }

  // Tail CONNECTION index section (O(1) discovery target)
  const uint64_t index_pos = static_cast<uint64_t>(bag.size());
  auto c0 = makeRos1ConnectionRecord(0, "/imu", "sensor_msgs/Imu");
  auto c1 = makeRos1ConnectionRecord(1, "/lidar", "sensor_msgs/PointCloud2");
  auto c2 = makeRos1ConnectionRecord(2, "/scan", "sensor_msgs/LaserScan");
  auto c3 = makeRos1ConnectionRecord(3, "/meta", "custom/Unknown");
  pushBytes(bag, c0.data(), c0.size());
  pushBytes(bag, c1.data(), c1.size());
  pushBytes(bag, c2.data(), c2.size());
  pushBytes(bag, c3.data(), c3.size());

  // Patch BAG_HEADER with actual index_pos
  auto patched_bh = makeBagHeaderRec(index_pos, 4, 2);
  std::memcpy(bag.data() + bh_offset, patched_bh.data(), patched_bh.size());

  std::ofstream out(bag_path, std::ios::binary);
  out.write(reinterpret_cast<const char*>(bag.data()), static_cast<std::streamsize>(bag.size()));
  return bag_path.string();
}

void alignCdr(std::vector<uint8_t>& buf, size_t origin, size_t alignment) {
  const size_t rel = buf.size() - origin;
  const size_t rem = rel % alignment;
  if (rem != 0) buf.resize(buf.size() + (alignment - rem), 0);
}

void pushCdrString(std::vector<uint8_t>& buf, size_t origin, const std::string& s) {
  alignCdr(buf, origin, 4);
  pushPod(buf, static_cast<uint32_t>(s.size() + 1));
  pushBytes(buf, s.data(), s.size());
  buf.push_back('\0');
}

std::vector<uint8_t> makeCdrOdometry(int32_t sec, uint32_t nsec) {
  std::vector<uint8_t> b = {0x00, 0x01, 0x00, 0x00};
  const size_t origin = 4;
  pushPod(b, sec);
  pushPod(b, nsec);
  pushCdrString(b, origin, "odom");
  pushCdrString(b, origin, "base_footprint");
  alignCdr(b, origin, 8);
  pushPod(b, 1.5); pushPod(b, -2.5); pushPod(b, 0.0);
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 1.0);
  for (int i = 0; i < 36; ++i) pushPod(b, 0.0);
  pushPod(b, 0.5); pushPod(b, 0.0); pushPod(b, 0.0);
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 0.1);
  for (int i = 0; i < 36; ++i) pushPod(b, 0.0);
  return b;
}

std::vector<uint8_t> makeCdrLaserScan(int32_t sec, uint32_t nsec) {
  std::vector<uint8_t> b = {0x00, 0x01, 0x00, 0x00};
  const size_t origin = 4;
  pushPod(b, sec);
  pushPod(b, nsec);
  pushCdrString(b, origin, "laser_2d");
  alignCdr(b, origin, 4);
  pushPod(b, -3.14F); pushPod(b, 3.14F); pushPod(b, 0.25F);
  pushPod(b, 0.0F); pushPod(b, 0.05F); pushPod(b, 0.15F); pushPod(b, 12.0F);
  pushPod(b, static_cast<uint32_t>(2));
  pushPod(b, 2.0F); pushPod(b, 3.5F);
  pushPod(b, static_cast<uint32_t>(0));
  return b;
}

void pushMcapString(std::vector<uint8_t>& buf, const std::string& s) {
  pushPod(buf, static_cast<uint32_t>(s.size()));
  pushBytes(buf, s.data(), s.size());
}

void pushMcapRecord(std::vector<uint8_t>& buf, uint8_t op, const std::vector<uint8_t>& payload) {
  buf.push_back(op);
  pushPod(buf, static_cast<uint64_t>(payload.size()));
  pushBytes(buf, payload.data(), payload.size());
}

// Writes an MCAP with Chunk + Summary section + Footer at EOF - 37.
std::string writeMcapWithSummaryAndChunk(const fs::path& dir, bool use_zstd = false) {
  const fs::path bag_dir = dir / (use_zstd ? "ros2_zstd" : "ros2_mcap_chunked");
  fs::create_directories(bag_dir);
  {
    std::ofstream meta(bag_dir / "metadata.yaml");
    meta << "rosbag2_bagfile_information:\n"
         << "  storage_identifier: mcap\n"
         << "  duration:\n"
         << "    nanoseconds: 4000000000\n"
         << "  message_count: 2\n"
         << "  relative_file_paths:\n"
         << "    - data_0.mcap\n";
  }

  std::vector<uint8_t> mcap;
  const uint8_t magic[8] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};
  pushBytes(mcap, magic, 8);
  {
    std::vector<uint8_t> hdr;
    pushMcapString(hdr, "ros2");
    pushMcapString(hdr, "ourrosbag_test");
    pushMcapRecord(mcap, 0x01, hdr);
  }

  auto makeSchemaRec = [](uint16_t sid, const std::string& name) {
    std::vector<uint8_t> sch, rec;
    pushPod(sch, sid);
    pushMcapString(sch, name);
    pushMcapString(sch, "ros2msg");
    pushPod(sch, static_cast<uint32_t>(0));
    pushMcapRecord(rec, 0x03, sch);
    return rec;
  };
  auto makeChannelRec = [](uint16_t cid, uint16_t sid, const std::string& topic) {
    std::vector<uint8_t> ch, rec;
    pushPod(ch, cid);
    pushPod(ch, sid);
    pushMcapString(ch, topic);
    pushMcapString(ch, "cdr");
    pushPod(ch, static_cast<uint32_t>(0));
    pushMcapRecord(rec, 0x04, ch);
    return rec;
  };

  // Chunk containing Schema + Channel + 2 Messages
  {
    std::vector<uint8_t> inner;
    auto s1 = makeSchemaRec(1, "nav_msgs/msg/Odometry");
    auto s2 = makeSchemaRec(2, "sensor_msgs/msg/LaserScan");
    auto c1 = makeChannelRec(10, 1, "/odom");
    auto c2 = makeChannelRec(11, 2, "/scan2d");
    pushBytes(inner, s1.data(), s1.size());
    pushBytes(inner, s2.data(), s2.size());
    pushBytes(inner, c1.data(), c1.size());
    pushBytes(inner, c2.data(), c2.size());

    {
      std::vector<uint8_t> msg;
      pushPod(msg, static_cast<uint16_t>(10));
      pushPod(msg, static_cast<uint32_t>(1));
      pushPod(msg, static_cast<uint64_t>(3000000000ULL));
      pushPod(msg, static_cast<uint64_t>(3000000000ULL));
      const auto cdr = makeCdrOdometry(3, 0);
      pushBytes(msg, cdr.data(), cdr.size());
      pushMcapRecord(inner, 0x05, msg);
    }
    {
      std::vector<uint8_t> msg;
      pushPod(msg, static_cast<uint16_t>(11));
      pushPod(msg, static_cast<uint32_t>(1));
      pushPod(msg, static_cast<uint64_t>(4000000000ULL));
      pushPod(msg, static_cast<uint64_t>(4000000000ULL));
      const auto cdr = makeCdrLaserScan(4, 0);
      pushBytes(msg, cdr.data(), cdr.size());
      pushMcapRecord(inner, 0x05, msg);
    }

    std::vector<uint8_t> chunk_payload;
    pushPod(chunk_payload, static_cast<uint64_t>(3000000000ULL));
    pushPod(chunk_payload, static_cast<uint64_t>(4000000000ULL));
    pushPod(chunk_payload, static_cast<uint64_t>(inner.size()));
    pushPod(chunk_payload, static_cast<uint32_t>(0));

    if (use_zstd) {
#ifdef OURROSBAG_HAVE_ZSTD
      std::vector<uint8_t> comp(ZSTD_compressBound(inner.size()));
      const size_t csz = ZSTD_compress(comp.data(), comp.size(), inner.data(), inner.size(), 1);
      comp.resize(csz);
      pushMcapString(chunk_payload, "zstd");
      pushPod(chunk_payload, static_cast<uint64_t>(comp.size()));
      pushBytes(chunk_payload, comp.data(), comp.size());
#endif
    } else {
      pushMcapString(chunk_payload, "");
      pushPod(chunk_payload, static_cast<uint64_t>(inner.size()));
      pushBytes(chunk_payload, inner.data(), inner.size());
    }
    pushMcapRecord(mcap, 0x06, chunk_payload);
  }

  // DataEnd (0x0F)
  {
    std::vector<uint8_t> de(4, 0);
    pushMcapRecord(mcap, 0x0F, de);
  }

  // Summary section for O(1) discovery via Footer @ EOF - 37
  const uint64_t summary_start = static_cast<uint64_t>(mcap.size());
  {
    auto s1 = makeSchemaRec(1, "nav_msgs/msg/Odometry");
    auto s2 = makeSchemaRec(2, "sensor_msgs/msg/LaserScan");
    auto c1 = makeChannelRec(10, 1, "/odom");
    auto c2 = makeChannelRec(11, 2, "/scan2d");
    pushBytes(mcap, s1.data(), s1.size());
    pushBytes(mcap, s2.data(), s2.size());
    pushBytes(mcap, c1.data(), c1.size());
    pushBytes(mcap, c2.data(), c2.size());
  }

  // Footer (20 bytes payload -> 29 bytes record + 8 bytes magic = 37 bytes from EOF)
  {
    std::vector<uint8_t> ftr;
    pushPod(ftr, summary_start);
    pushPod(ftr, static_cast<uint64_t>(0));
    pushPod(ftr, static_cast<uint32_t>(0));
    pushMcapRecord(mcap, 0x02, ftr);
  }
  pushBytes(mcap, magic, 8);

  std::ofstream out(bag_dir / "data_0.mcap", std::ios::binary);
  out.write(reinterpret_cast<const char*>(mcap.data()), static_cast<std::streamsize>(mcap.size()));
  return bag_dir.string();
}

// ── Tests ────────────────────────────────────────────────────────────────────

void testConfigLoading() {
  TempDir tmp("cfg");
  const fs::path cfg_path = tmp.path / "test.yml";
  {
    std::ofstream f(cfg_path);
    f << "bag_path: \"foo/bar.bag\"\n"
      << "topics:\n"
      << "  - /imu\n"
      << "  - /lidar\n"
      << "playback:\n"
      << "  speed: 2.5\n"
      << "  loop: true\n"
      << "  start_time: 1.5\n"
      << "  end_time: 10.0\n"
      << "  timestamp_mode: bag\n"
      << "output:\n"
      << "  pointcloud_format: mid360\n"
      << "  imu_accel_unit: mps2\n"
      << "  lidar_id: 3\n";
  }
  const auto cfg = ourrosbag::loadConfig(cfg_path.string());
  CHECK(cfg.bag_path == "foo/bar.bag");
  CHECK(cfg.topics.size() == 2);
  CHECK_NEAR(cfg.playback.speed, 2.5, 1e-9);
  CHECK(cfg.playback.loop == true);
  CHECK(cfg.playback.timestamp_mode == ourrosbag::TimestampMode::BAG);
  CHECK(cfg.output.pointcloud_format == ourrosbag::PointCloudWireFormat::MID360);
  CHECK_NEAR(cfg.output.imu_accel_scale, 1.0, 1e-9);
  CHECK(cfg.output.lidar_id == 3);
}

void testValidationErrors() {
  TempDir tmp("val");
  {
    ourrosbag::BagConfig cfg;
    cfg.bag_path = (tmp.path / "missing.bag").string();
    bool threw = false;
    try { ourrosbag::BagReader r(cfg); } catch (const std::exception&) { threw = true; }
    CHECK(threw);
  }
  {
    const fs::path txt = tmp.path / "not_a_bag.txt";
    std::ofstream(txt) << "hello";
    ourrosbag::BagConfig cfg;
    cfg.bag_path = txt.string();
    bool threw = false;
    try { ourrosbag::BagReader r(cfg); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
  }
  {
    const fs::path bad_dir = tmp.path / "empty_v3";
    fs::create_directories(bad_dir);
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bad_dir.string();
    bool threw = false;
    try { ourrosbag::BagReader r(cfg); } catch (const std::runtime_error&) { threw = true; }
    CHECK(threw);
  }
}

void testRos1StreamingIndexedMultiChunkAndWireContracts() {
  TempDir tmp("ros1_idx");
  const std::string bag_path = writeIndexedRos1Bag(tmp.path, false);

  ourrosbag::BagConfig cfg;
  cfg.bag_path = bag_path;
  ourrosbag::BagReader reader(cfg);
  CHECK(reader.version() == ourrosbag::BagVersion::V2_ROS1);

  const auto topics = reader.availableTopics();
  CHECK(topics.size() == 4);
  CHECK(topics.at("/imu") == "sensor_msgs/Imu");
  CHECK(topics.at("/lidar") == "sensor_msgs/PointCloud2");
  CHECK(topics.at("/scan") == "sensor_msgs/LaserScan");
  CHECK(topics.at("/meta") == "custom/Unknown");

  ourrosbag::MessageDecoder decoder;
  std::vector<ourrosbag::ParsedMessage> parsed;
  reader.readMessages([&](const ourrosbag::RawMessage& raw) {
    parsed.push_back(decoder.decode(raw));
    return true;
  });
  CHECK(parsed.size() == 4);

  // Verify UnknownMsg does NOT increment WireSerializer::seq_
  ourrosbag::OutputConfig out_cfg;
  out_cfg.pointcloud_format = ourrosbag::PointCloudWireFormat::XYZI;
  ourrosbag::WireSerializer ser(out_cfg);
  const auto p_imu = ser.serialize(parsed[0]);
  CHECK(ser.emittedSequence() == 1);
  const auto p_unk = ser.serialize(parsed[1]);
  CHECK(p_unk.output_id == "unknown");
  CHECK(ser.emittedSequence() == 1);  // unchanged!

  // Verify XYZI fast path
  const auto p_xyzi = ser.serialize(parsed[2]);
  CHECK(ser.emittedSequence() == 2);
  CHECK(p_xyzi.output_id == "pointcloud");
  CHECK(p_xyzi.bytes.size() == 12 + 2 * 16);
  float x0 = 0.0F, inten1 = 0.0F;
  std::memcpy(&x0, p_xyzi.bytes.data() + 12, 4);
  std::memcpy(&inten1, p_xyzi.bytes.data() + 12 + 16 + 12, 4);
  CHECK_NEAR(x0, 1.0F, 1e-6);
  CHECK_NEAR(inten1, 99.0F, 1e-6);

  // Verify LaserScan scan.sensor/v1 binary layout (40B header + 3 * 4B ranges)
  const auto p_scan = ser.serialize(parsed[3]);
  CHECK(p_scan.output_id == "scan");
  CHECK(p_scan.is_binary);
  CHECK(p_scan.bytes.size() == 40 + 3 * 4);
  double scan_stamp = 0.0, scan_time = 0.0;
  float angle_min = 0.0F, angle_inc = 0.0F, r2 = 0.0F;
  uint32_t n_ranges = 0;
  std::memcpy(&scan_stamp, p_scan.bytes.data(), 8);
  std::memcpy(&scan_time, p_scan.bytes.data() + 8, 8);
  std::memcpy(&angle_min, p_scan.bytes.data() + 16, 4);
  std::memcpy(&angle_inc, p_scan.bytes.data() + 20, 4);
  std::memcpy(&n_ranges, p_scan.bytes.data() + 36, 4);
  std::memcpy(&r2, p_scan.bytes.data() + 40 + 8, 4);
  CHECK_NEAR(scan_stamp, 2.5, 1e-6);
  CHECK_NEAR(scan_time, 0.1, 1e-5);
  CHECK_NEAR(angle_min, -1.5F, 1e-6);
  CHECK_NEAR(angle_inc, 0.5F, 1e-6);
  CHECK(n_ranges == 3);
  CHECK_NEAR(r2, 4.0F, 1e-6);

  // Verify XYZITRR & MID360 fast paths match fallback
  const auto* pc = std::get_if<ourrosbag::PointCloud2Msg>(&parsed[2].payload);
  CHECK(pc != nullptr);
  if (pc) {
    const auto flio = ourrosbag::serializePointCloudXyzitrr(9, 2.0, *pc);
    CHECK(flio.size() == 40 + 2 * 24);
    CHECK(std::memcmp(flio.data(), "FLIO", 4) == 0);
    uint16_t ring1 = 0;
    std::memcpy(&ring1, flio.data() + 40 + 24 + 20, 2);
    CHECK(ring1 == 7);

    const auto mid = ourrosbag::serializePointCloudMid360(9, 2.0, 5, *pc);
    CHECK(mid.size() == 20 + 2 * 24);
    CHECK(mid[16] == 5);
    uint32_t off_ns = 0;
    std::memcpy(&off_ns, mid.data() + 20 + 16, 4);
    CHECK(off_ns == 1000000U);
  }
}

void testBigEndianPointCloudSwap() {
  ourrosbag::PointCloud2Msg cloud;
  cloud.width = 1;
  cloud.height = 1;
  cloud.point_step = 16;
  cloud.is_bigendian = true;
  cloud.fields = {
      {"x", 0, 7, 1}, {"y", 4, 7, 1}, {"z", 8, 7, 1}, {"intensity", 12, 7, 1},
  };
  cloud.data.resize(16);
  auto putBeF32 = [&](size_t off, float v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, 4);
    cloud.data[off + 0] = static_cast<uint8_t>((u >> 24) & 0xFF);
    cloud.data[off + 1] = static_cast<uint8_t>((u >> 16) & 0xFF);
    cloud.data[off + 2] = static_cast<uint8_t>((u >> 8) & 0xFF);
    cloud.data[off + 3] = static_cast<uint8_t>(u & 0xFF);
  };
  putBeF32(0, 3.25F);
  putBeF32(4, -1.5F);
  putBeF32(8, 7.0F);
  putBeF32(12, 88.0F);

  const auto xyzi = ourrosbag::serializePointCloudXyzi(1.0, cloud);
  float x = 0.0F, y = 0.0F, z = 0.0F, inten = 0.0F;
  std::memcpy(&x, xyzi.data() + 12, 4);
  std::memcpy(&y, xyzi.data() + 16, 4);
  std::memcpy(&z, xyzi.data() + 20, 4);
  std::memcpy(&inten, xyzi.data() + 24, 4);
  CHECK_NEAR(x, 3.25F, 1e-6);
  CHECK_NEAR(y, -1.5F, 1e-6);
  CHECK_NEAR(z, 7.0F, 1e-6);
  CHECK_NEAR(inten, 88.0F, 1e-6);
}

void testRos2McapChunkSummaryAndCdr() {
  TempDir tmp("ros2_chunked");
  const std::string bag_dir = writeMcapWithSummaryAndChunk(tmp.path, false);

  ourrosbag::BagConfig cfg;
  cfg.bag_path = bag_dir;
  ourrosbag::BagReader reader(cfg);
  CHECK(reader.version() == ourrosbag::BagVersion::V3_ROS2);

  // Uses MCAP Footer @ EOF - 37 summary section
  const auto topics = reader.availableTopics();
  CHECK(topics.size() == 2);
  CHECK(topics.at("/odom") == "nav_msgs/msg/Odometry");
  CHECK(topics.at("/scan2d") == "sensor_msgs/msg/LaserScan");

  ourrosbag::MessageDecoder decoder;
  std::vector<ourrosbag::ParsedMessage> msgs;
  reader.readMessages([&](const ourrosbag::RawMessage& raw) {
    msgs.push_back(decoder.decode(raw));
    return true;
  });
  CHECK(msgs.size() == 2);

  const auto* odom = std::get_if<ourrosbag::OdometryMsg>(&msgs[0].payload);
  CHECK(odom != nullptr);
  if (odom) {
    CHECK_NEAR(odom->position.x, 1.5, 1e-9);
    CHECK_NEAR(odom->position.y, -2.5, 1e-9);
  }
  const auto* scan = std::get_if<ourrosbag::LaserScanMsg>(&msgs[1].payload);
  CHECK(scan != nullptr);
  if (scan) {
    CHECK(scan->header.frame_id == "laser_2d");
    CHECK(scan->ranges.size() == 2);
    CHECK_NEAR(scan->ranges[1], 3.5F, 1e-6);
  }
}

void testCompressedChunksIfEnabled() {
#ifdef OURROSBAG_HAVE_ZSTD
  {
    TempDir tmp("zstd_mcap");
    const std::string bag_dir = writeMcapWithSummaryAndChunk(tmp.path, true);
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_dir;
    ourrosbag::BagReader reader(cfg);
    ourrosbag::MessageDecoder decoder;
    size_t n = 0;
    reader.readMessages([&](const ourrosbag::RawMessage& raw) {
      decoder.decode(raw);
      ++n;
      return true;
    });
    CHECK(n == 2);
  }
#endif
#ifdef OURROSBAG_HAVE_BZ2
  {
    TempDir tmp("bz2_bag");
    const std::string bag_path = writeIndexedRos1Bag(tmp.path, true);
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_path;
    ourrosbag::BagReader reader(cfg);
    ourrosbag::MessageDecoder decoder;
    size_t n = 0;
    reader.readMessages([&](const ourrosbag::RawMessage& raw) {
      decoder.decode(raw);
      ++n;
      return true;
    });
    CHECK(n == 4);
  }
#endif
}

void testPlayerShiftedLoopMonotonicAndPause() {
  TempDir tmp("player_shift");
  const std::string bag_path = writeIndexedRos1Bag(tmp.path, false);

  // Shifted timestamps across 2 loops stay strictly monotonic and preserve dt.
  {
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_path;
    cfg.topics = {"/imu", "/lidar"};
    cfg.playback.loop = true;
    cfg.playback.timestamp_mode = ourrosbag::TimestampMode::SHIFTED;

    ourrosbag::BagReader reader(cfg);
    ourrosbag::MessageDecoder decoder;
    ourrosbag::Player player(cfg);
    player.setSleepDisabledForTest(true);
    player.setBaseEpochForTest(1000.0);

    std::vector<double> stamps;
    player.run(reader, decoder, [&](const ourrosbag::ParsedMessage& m) {
      stamps.push_back(m.output_timestamp_sec);
      if (stamps.size() >= 4) player.stop();
      return stamps.size() < 4;
    });
    CHECK(stamps.size() == 4);
    CHECK_NEAR(stamps[0], 1000.0, 1e-9);
    CHECK_NEAR(stamps[1], 1001.0, 1e-9);
    CHECK(stamps[2] > stamps[1]);
    CHECK_NEAR(stamps[3] - stamps[2], 1.0, 1e-9);
  }

  // Pause/resume + Recorder
  {
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_path;
    cfg.topics = {"/imu", "/lidar"};
    ourrosbag::BagReader reader(cfg);
    ourrosbag::MessageDecoder decoder;
    ourrosbag::WireSerializer ser(cfg.output);
    ourrosbag::Player player(cfg);
    player.setSleepDisabledForTest(true);
    ourrosbag::Recorder rec((tmp.path / "session").string());

    player.pause();
    CHECK(player.isPaused());
    std::atomic<bool> resumed{false};
    std::thread resumer([&]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      resumed.store(true);
      player.resume();
    });

    size_t count = player.run(reader, decoder, [&](const ourrosbag::ParsedMessage& m) {
      rec.record(m, ser.serialize(m));
      return true;
    });
    resumer.join();
    rec.close();

    CHECK(resumed.load());
    CHECK(!player.isPaused());
    CHECK(count == 2);
    CHECK(fs::exists(tmp.path / "session" / "imu.jsonl"));
    CHECK(fs::exists(tmp.path / "session" / "pointcloud.bin"));
    CHECK(fs::exists(tmp.path / "session" / "session.json"));
  }
}

}  // namespace

int main() {
  testConfigLoading();
  testValidationErrors();
  testRos1StreamingIndexedMultiChunkAndWireContracts();
  testBigEndianPointCloudSwap();
  testRos2McapChunkSummaryAndCdr();
  testCompressedChunksIfEnabled();
  testPlayerShiftedLoopMonotonicAndPause();

  if (g_failures == 0) {
    std::cout << "[ourrosbag_tests] All tests passed.\n";
    return 0;
  }
  std::cerr << "[ourrosbag_tests] " << g_failures << " failure(s).\n";
  return 1;
}
