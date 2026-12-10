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
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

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
  // orientation x,y,z,w + 9 cov
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 1.0);
  for (int i = 0; i < 9; ++i) pushPod(b, 0.0);
  // angular velocity + 9 cov
  pushPod(b, 0.1); pushPod(b, 0.2); pushPod(b, 0.3);
  for (int i = 0; i < 9; ++i) pushPod(b, 0.0);
  // linear acceleration + 9 cov
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, az);
  for (int i = 0; i < 9; ++i) pushPod(b, 0.0);
  return b;
}

std::vector<uint8_t> makeRos1PointCloud2(uint32_t sec, uint32_t nsec) {
  auto b = makeRos1Header(1, sec, nsec, "lidar_link");
  pushPod(b, static_cast<uint32_t>(1));   // height
  pushPod(b, static_cast<uint32_t>(2));   // width
  pushPod(b, static_cast<uint32_t>(6));   // 6 fields: x,y,z,intensity,ring,time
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
  addField("ring", 20, 4);  // UINT16
  b.push_back(0);           // is_bigendian
  pushPod(b, static_cast<uint32_t>(24));  // point_step
  pushPod(b, static_cast<uint32_t>(48));  // row_step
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
  b.push_back(1);  // is_dense
  return b;
}

std::string writeSyntheticRos1Bag(const fs::path& dir) {
  const fs::path bag_path = dir / "test.bag";
  std::vector<uint8_t> bag;
  const char magic[] = "#ROSBAG V2.0\n";
  pushBytes(bag, magic, 13);

  // Connection 0: /imu
  {
    std::vector<uint8_t> hdr, data;
    uint8_t op = 0x07;
    uint32_t conn = 0;
    pushRos1Field(hdr, "op", &op, 1);
    pushRos1Field(hdr, "conn", &conn, 4);
    pushRos1FieldStr(hdr, "topic", "/imu");
    pushRos1FieldStr(data, "topic", "/imu");
    pushRos1FieldStr(data, "type", "sensor_msgs/Imu");
    pushRos1Record(bag, hdr, data);
  }
  // Connection 1: /lidar
  {
    std::vector<uint8_t> hdr, data;
    uint8_t op = 0x07;
    uint32_t conn = 1;
    pushRos1Field(hdr, "op", &op, 1);
    pushRos1Field(hdr, "conn", &conn, 4);
    pushRos1FieldStr(hdr, "topic", "/lidar");
    pushRos1FieldStr(data, "topic", "/lidar");
    pushRos1FieldStr(data, "type", "sensor_msgs/PointCloud2");
    pushRos1Record(bag, hdr, data);
  }
  // Chunk containing 2 messages
  {
    std::vector<uint8_t> chunk_body;
    // Msg 1: /imu at t=1.0s
    {
      std::vector<uint8_t> mhdr;
      uint8_t op = 0x02;
      uint32_t conn = 0;
      uint32_t tpair[2] = {1, 0};
      pushRos1Field(mhdr, "op", &op, 1);
      pushRos1Field(mhdr, "conn", &conn, 4);
      pushRos1Field(mhdr, "time", tpair, 8);
      pushRos1Record(chunk_body, mhdr, makeRos1Imu(1, 0, 9.80665));
    }
    // Msg 2: /lidar at t=2.0s
    {
      std::vector<uint8_t> mhdr;
      uint8_t op = 0x02;
      uint32_t conn = 1;
      uint32_t tpair[2] = {2, 0};
      pushRos1Field(mhdr, "op", &op, 1);
      pushRos1Field(mhdr, "conn", &conn, 4);
      pushRos1Field(mhdr, "time", tpair, 8);
      pushRos1Record(chunk_body, mhdr, makeRos1PointCloud2(2, 0));
    }
    std::vector<uint8_t> chdr;
    uint8_t op = 0x05;
    uint32_t usize = static_cast<uint32_t>(chunk_body.size());
    pushRos1Field(chdr, "op", &op, 1);
    pushRos1FieldStr(chdr, "compression", "none");
    pushRos1Field(chdr, "size", &usize, 4);
    pushRos1Record(bag, chdr, chunk_body);
  }

  std::ofstream out(bag_path, std::ios::binary);
  out.write(reinterpret_cast<const char*>(bag.data()), static_cast<std::streamsize>(bag.size()));
  return bag_path.string();
}

void alignCdr(std::vector<uint8_t>& buf, size_t origin, size_t alignment) {
  const size_t rel = buf.size() - origin;
  const size_t rem = rel % alignment;
  if (rem != 0) {
    buf.resize(buf.size() + (alignment - rem), 0);
  }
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
  pushPod(b, 1.5); pushPod(b, -2.5); pushPod(b, 0.0);  // position
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 1.0);  // quat
  for (int i = 0; i < 36; ++i) pushPod(b, 0.0);
  pushPod(b, 0.5); pushPod(b, 0.0); pushPod(b, 0.0);  // linear vel
  pushPod(b, 0.0); pushPod(b, 0.0); pushPod(b, 0.1);  // angular vel
  for (int i = 0; i < 36; ++i) pushPod(b, 0.0);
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

std::string writeSyntheticRos2McapBag(const fs::path& dir) {
  const fs::path bag_dir = dir / "ros2_mcap_bag";
  fs::create_directories(bag_dir);
  {
    std::ofstream meta(bag_dir / "metadata.yaml");
    meta << "rosbag2_bagfile_information:\n"
         << "  storage_identifier: mcap\n"
         << "  duration:\n"
         << "    nanoseconds: 3000000000\n"
         << "  message_count: 1\n"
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
  {
    std::vector<uint8_t> sch;
    pushPod(sch, static_cast<uint16_t>(1));
    pushMcapString(sch, "nav_msgs/msg/Odometry");
    pushMcapString(sch, "ros2msg");
    pushPod(sch, static_cast<uint32_t>(0));
    pushMcapRecord(mcap, 0x03, sch);
  }
  {
    std::vector<uint8_t> ch;
    pushPod(ch, static_cast<uint16_t>(10));  // channel_id
    pushPod(ch, static_cast<uint16_t>(1));   // schema_id
    pushMcapString(ch, "/odom");
    pushMcapString(ch, "cdr");
    pushPod(ch, static_cast<uint32_t>(0));   // empty metadata map
    pushMcapRecord(mcap, 0x04, ch);
  }
  {
    std::vector<uint8_t> msg;
    pushPod(msg, static_cast<uint16_t>(10));
    pushPod(msg, static_cast<uint32_t>(1));
    pushPod(msg, static_cast<uint64_t>(3000000000ULL));
    pushPod(msg, static_cast<uint64_t>(3000000000ULL));
    const auto cdr = makeCdrOdometry(3, 0);
    pushBytes(msg, cdr.data(), cdr.size());
    pushMcapRecord(mcap, 0x05, msg);
  }
  {
    std::vector<uint8_t> ftr(20, 0);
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
      << "output:\n"
      << "  pointcloud_format: mid360\n"
      << "  imu_accel_unit: mps2\n"
      << "  lidar_id: 3\n";
  }
  const auto cfg = ourrosbag::loadConfig(cfg_path.string());
  CHECK(cfg.bag_path == "foo/bar.bag");
  CHECK(cfg.topics.size() == 2);
  CHECK(cfg.topics[0] == "/imu");
  CHECK_NEAR(cfg.playback.speed, 2.5, 1e-9);
  CHECK(cfg.playback.loop == true);
  CHECK_NEAR(cfg.playback.start_time, 1.5, 1e-9);
  CHECK(cfg.playback.end_time.has_value());
  CHECK_NEAR(*cfg.playback.end_time, 10.0, 1e-9);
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

void testRos1BagReadDecodeAndWireFormats() {
  TempDir tmp("ros1");
  const std::string bag_path = writeSyntheticRos1Bag(tmp.path);

  ourrosbag::BagConfig cfg;
  cfg.bag_path = bag_path;
  ourrosbag::BagReader reader(cfg);
  CHECK(reader.version() == ourrosbag::BagVersion::V2_ROS1);

  const auto topics = reader.availableTopics();
  CHECK(topics.size() == 2);
  CHECK(topics.at("/imu") == "sensor_msgs/Imu");
  CHECK(topics.at("/lidar") == "sensor_msgs/PointCloud2");

  ourrosbag::MessageDecoder decoder;
  std::vector<ourrosbag::ParsedMessage> parsed;
  reader.readMessages([&](const ourrosbag::RawMessage& raw) {
    parsed.push_back(decoder.decode(raw));
    return true;
  });
  CHECK(parsed.size() == 2);
  CHECK(decoder.stats().totalMessages() == 2);

  // Verify IMU JSON matches contracts/sensor_formats.md IMU_JSON 1.0
  ourrosbag::OutputConfig out_cfg;
  out_cfg.pointcloud_format = ourrosbag::PointCloudWireFormat::XYZI;
  ourrosbag::WireSerializer ser_xyzi(out_cfg);
  const auto imu_pkt = ser_xyzi.serialize(parsed[0]);
  CHECK(imu_pkt.output_id == "imu");
  CHECK(!imu_pkt.is_binary);
  const std::string imu_json(imu_pkt.bytes.begin(), imu_pkt.bytes.end());
  CHECK(imu_json.find("\"header\":{\"timestamp\":1") != std::string::npos);
  CHECK(imu_json.find("\"linear_acceleration\":{\"x\":0,\"y\":0,\"z\":1}") != std::string::npos);

  // Verify XYZI binary wire layout: [f64 stamp][u32 N][N x 4 f32]
  const auto xyzi_pkt = ser_xyzi.serialize(parsed[1]);
  CHECK(xyzi_pkt.output_id == "pointcloud");
  CHECK(xyzi_pkt.is_binary);
  CHECK(xyzi_pkt.bytes.size() == 12 + 2 * 16);
  double stamp = 0.0;
  uint32_t n_pts = 0;
  float x0 = 0.0F, inten1 = 0.0F;
  std::memcpy(&stamp, xyzi_pkt.bytes.data(), 8);
  std::memcpy(&n_pts, xyzi_pkt.bytes.data() + 8, 4);
  std::memcpy(&x0, xyzi_pkt.bytes.data() + 12, 4);
  std::memcpy(&inten1, xyzi_pkt.bytes.data() + 12 + 16 + 12, 4);
  CHECK_NEAR(stamp, 2.0, 1e-9);
  CHECK(n_pts == 2);
  CHECK_NEAR(x0, 1.0F, 1e-6);
  CHECK_NEAR(inten1, 99.0F, 1e-6);

  // Verify XYZITRR (FLIO v1) wire layout: 40B header + 2 * 24B
  out_cfg.pointcloud_format = ourrosbag::PointCloudWireFormat::XYZITRR;
  ourrosbag::WireSerializer ser_flio(out_cfg);
  const auto flio_pkt = ser_flio.serialize(parsed[1]);
  CHECK(flio_pkt.bytes.size() == 40 + 2 * 24);
  CHECK(std::memcmp(flio_pkt.bytes.data(), "FLIO", 4) == 0);
  uint16_t hdr_len = 0, stride = 0, ring1 = 0;
  std::memcpy(&hdr_len, flio_pkt.bytes.data() + 8, 2);
  std::memcpy(&stride, flio_pkt.bytes.data() + 10, 2);
  std::memcpy(&ring1, flio_pkt.bytes.data() + 40 + 24 + 20, 2);
  CHECK(hdr_len == 40);
  CHECK(stride == 24);
  CHECK(ring1 == 7);

  // Verify MID360 wire layout: 20B header + 2 * 24B
  out_cfg.pointcloud_format = ourrosbag::PointCloudWireFormat::MID360;
  out_cfg.lidar_id = 5;
  ourrosbag::WireSerializer ser_mid(out_cfg);
  const auto mid_pkt = ser_mid.serialize(parsed[1]);
  CHECK(mid_pkt.bytes.size() == 20 + 2 * 24);
  CHECK(mid_pkt.bytes[16] == 5);
  uint32_t off_ns = 0;
  std::memcpy(&off_ns, mid_pkt.bytes.data() + 20 + 16, 4);
  CHECK(off_ns == 1000000U);  // 0.001s -> 1,000,000 ns
}

void testRos2McapReadAndCdrDecode() {
  TempDir tmp("ros2");
  const std::string bag_dir = writeSyntheticRos2McapBag(tmp.path);

  ourrosbag::BagConfig cfg;
  cfg.bag_path = bag_dir;
  ourrosbag::BagReader reader(cfg);
  CHECK(reader.version() == ourrosbag::BagVersion::V3_ROS2);
  CHECK(reader.v3Metadata().storage_identifier == "mcap");
  CHECK(reader.v3Metadata().duration_ns == 3000000000ULL);

  const auto topics = reader.availableTopics();
  CHECK(topics.at("/odom") == "nav_msgs/msg/Odometry");

  ourrosbag::MessageDecoder decoder;
  std::vector<ourrosbag::ParsedMessage> msgs;
  reader.readMessages([&](const ourrosbag::RawMessage& raw) {
    msgs.push_back(decoder.decode(raw));
    return true;
  });
  CHECK(msgs.size() == 1);
  const auto* odom = std::get_if<ourrosbag::OdometryMsg>(&msgs[0].payload);
  CHECK(odom != nullptr);
  if (odom) {
    CHECK(odom->header.frame_id == "odom");
    CHECK(odom->child_frame_id == "base_footprint");
    CHECK_NEAR(odom->position.x, 1.5, 1e-9);
    CHECK_NEAR(odom->position.y, -2.5, 1e-9);
    CHECK_NEAR(odom->linear_velocity.x, 0.5, 1e-9);
    CHECK_NEAR(odom->angular_velocity.z, 0.1, 1e-9);
  }
}

void testPlayerPauseResumeRangeAndRecorder() {
  TempDir tmp("player");
  const std::string bag_path = writeSyntheticRos1Bag(tmp.path);

  // Filter range [1.5s, 2.5s] -> only /lidar at t=2.0s
  {
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_path;
    cfg.playback.start_time = 1.5;
    cfg.playback.end_time = 2.5;
    ourrosbag::BagReader reader(cfg);
    ourrosbag::MessageDecoder decoder;
    ourrosbag::Player player(cfg);
    player.setSleepDisabledForTest(true);

    std::vector<std::string> seen;
    player.run(reader, decoder, [&](const ourrosbag::ParsedMessage& m) {
      seen.push_back(m.topic);
      return true;
    });
    CHECK(seen.size() == 1);
    CHECK(seen[0] == "/lidar");
  }

  // Pause / resume + Recorder
  {
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_path;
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
      std::this_thread::sleep_for(std::chrono::milliseconds(80));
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
    CHECK(rec.totalRecorded() == 2);
    CHECK(fs::exists(tmp.path / "session" / "imu.jsonl"));
    CHECK(fs::exists(tmp.path / "session" / "pointcloud.bin"));
    CHECK(fs::exists(tmp.path / "session" / "session.json"));
  }
}

}  // namespace

int main() {
  testConfigLoading();
  testValidationErrors();
  testRos1BagReadDecodeAndWireFormats();
  testRos2McapReadAndCdrDecode();
  testPlayerPauseResumeRangeAndRecorder();

  if (g_failures == 0) {
    std::cout << "[ourrosbag_tests] All tests passed.\n";
    return 0;
  }
  std::cerr << "[ourrosbag_tests] " << g_failures << " failure(s).\n";
  return 1;
}
