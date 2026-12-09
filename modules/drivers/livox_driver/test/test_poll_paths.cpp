// /2 source mode through the vendor threads, with synthetic packets (no lidar, network or SDK start):
// - the pub handler's frame timer (CheckTimer, both clock modes) gives each frame the receipts of its packets;
// - the poll threads only queue /2 outputs for main, never calling Dora. Dora's C API is replaced here by a counter
//   (this binary does not link the Dora node library), and the legacy test shows the counter sees their sends.
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <thread>
#include "comm/ldq.h"
#include "comm/pub_handler.h"
#include "dora_node.h"
#include "execution_source.hpp"
#include "lddc_dora.h"
#include "lds.h"
extern "C" {
#include "node_api.h"
}
using namespace livox_ros;
using namespace std::chrono_literals;

static std::atomic<int> g_sends{0};
extern "C" int dora_send_output(void*, const char*, size_t, const char*, size_t) {
  ++g_sends;
  return 0;
}

namespace {

std::vector<uint8_t> eth_packet(uint8_t time_type, uint64_t time_ns) {
  const uint16_t dots = 2;
  std::vector<uint8_t> bytes(sizeof(LivoxLidarEthernetPacket) - 1 + dots * sizeof(LivoxLidarCartesianHighRawPoint));
  auto* p = reinterpret_cast<LivoxLidarEthernetPacket*>(bytes.data());
  p->length = static_cast<uint16_t>(bytes.size());
  p->time_interval = 1;  // 0.1 us
  p->dot_num = dots;
  p->data_type = kLivoxLidarCartesianCoordinateHighData;
  p->time_type = time_type;
  std::memcpy(p->timestamp, &time_ns, sizeof(time_ns));
  return bytes;
}

void deliver(PubHandler& handler, std::vector<uint8_t> bytes) {  // as the SDK's network thread does
  PubHandler::OnLivoxLidarPointCloudCallback(7, LivoxLidarDeviceType::kLivoxLidarTypeMid360,
                                             reinterpret_cast<LivoxLidarEthernetPacket*>(bytes.data()), &handler);
}

struct Frames {
  std::mutex m;
  std::condition_variable cv;
  std::vector<livox_dora::ReceiptSpan> receipts;  // receipt[0] of every frame with points
  static void on_frame(PointFrame* frame, void* self) {
    auto* f = static_cast<Frames*>(self);
    if (frame->lidar_num == 0) return;
    std::lock_guard<std::mutex> lock(f->m);
    f->receipts.push_back(frame->receipt[0]);
    f->cv.notify_all();
  }
  bool wait(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(m);
    return cv.wait_for(lock, timeout, [&] { return !receipts.empty(); });
  }
  livox_dora::ReceiptSpan first() {  // the frame thread may still be adding frames
    std::lock_guard<std::mutex> lock(m);
    return receipts.front();
  }
};

int64_t realtime_minus_monotonic() {
  return static_cast<int64_t>(std::chrono::high_resolution_clock::now().time_since_epoch().count()) -
         static_cast<int64_t>(livox_dora::receipt_now_ns());
}

dora_nav::source::SourceConfig leaf() {
  dora_nav::source::SourceConfig c;
  c.source_id = "livox"; c.source_instance = "i1"; c.boot_id = "boot"; c.simulated = true;
  c.config_revision = "test"; c.frame = "livox_frame"; c.sample_delay_bound_ns = 0; c.clock_step_bound_ns = 1000;
  c.mapping = {"mono", "boot", 0, 0, 0, UINT64_MAX, true};
  return c;
}

// Lidar 0 sampling, with one placeable frame, one frame without receipts and one IMU sample queued.
void queue_lidar_data(Lds& lds) {
  LidarDevice& lidar = lds.lidars_[0];
  lidar.connect_state = kConnectStateSampling;
  ASSERT_TRUE(InitQueue(&lidar.data, 4));
  std::vector<PointXyzlt> points(2);
  PointPacket frame{};
  frame.points_num = 2;
  frame.points = points.data();
  livox_dora::ReceiptSpan receipt;
  receipt.add(5000, 6000);
  QueuePushAny(&lidar.data, reinterpret_cast<uint8_t*>(&frame), 6000, receipt);
  QueuePushAny(&lidar.data, reinterpret_cast<uint8_t*>(&frame), 7000, livox_dora::ReceiptSpan{});
  ImuData imu{};
  imu.acc_z = 1.0f;
  imu.time_stamp = 8000;
  imu.receipt_mono_ns = 7000;
  lidar.imu_data.Push(&imu);
}

}  // namespace

TEST(LivoxFrameTimer, ASynchronizedFrameTakesTheReceiptsOfItsPackets) {
  Frames frames;
  PubHandler handler;
  handler.SetPointCloudsCallback(&Frames::on_frame, &frames);
  handler.SetPointCloudConfig(10.0);
  const uint64_t before = livox_dora::receipt_now_ns();
  deliver(handler, eth_packet(kTimestampTypeGptpOrPtp, 10000000000ULL));  // the frame's start
  deliver(handler, eth_packet(kTimestampTypeGptpOrPtp, 10100000000ULL));  // 100 ms later: the frame is complete
  ASSERT_TRUE(frames.wait(2s));
  const uint64_t after = livox_dora::receipt_now_ns();
  const auto r = frames.first();
  ASSERT_TRUE(r.known);
  EXPECT_LE(before, r.first_ns);
  EXPECT_LE(r.first_ns, r.last_ns);
  EXPECT_LE(r.last_ns, after);
  const int64_t a = 10000000000LL - static_cast<int64_t>(r.first_ns), b = 10100000000LL - static_cast<int64_t>(r.last_ns);
  EXPECT_EQ(r.offset_lo_ns, std::min(a, b));  // both packets, each against its own receipt
  EXPECT_EQ(r.offset_hi_ns, std::max(a, b));
}

TEST(LivoxFrameTimer, AnUnsynchronizedFrameTakesTheReceiptsOfItsPackets) {
  Frames frames;
  PubHandler handler;
  handler.SetPointCloudsCallback(&Frames::on_frame, &frames);
  handler.SetPointCloudConfig(10.0);
  const uint64_t before = livox_dora::receipt_now_ns();
  const int64_t offset = realtime_minus_monotonic();
  bool framed = false;
  for (int i = 0; i < 50 && !framed; ++i) {  // paced by the host clock: every 100 ms
    deliver(handler, eth_packet(kTimestampTypeNoSync, 0));
    framed = frames.wait(20ms);
  }
  ASSERT_TRUE(framed);
  const auto r = frames.first();
  ASSERT_TRUE(r.known);
  EXPECT_LE(before, r.first_ns);
  EXPECT_LE(r.first_ns, r.last_ns);
  EXPECT_LE(r.last_ns, livox_dora::receipt_now_ns());
  EXPECT_NEAR(static_cast<double>(r.offset_lo_ns), static_cast<double>(offset), 50e6);  // host realtime vs receipt
  EXPECT_LT(r.offset_hi_ns - r.offset_lo_ns, 50000000);
}

TEST(LivoxPollPaths, InSourceModeThePollThreadsOnlyQueueForMain) {
  static Lds lds(10.0, kSourceRawLidar);  // static, like the driver's LdsLidar: its lidars start zeroed
  queue_lidar_data(lds);
  livox_dora::SourceStreams streams(leaf(), {"livox", "livox_imu"});
  streams.activate(0);
  livox_dora::ExecutionOutbox outbox(64);
  const int sends = g_sends.load();
  std::vector<std::string> ports;
  const auto take = [&] { outbox.flush([&](const livox_dora::Output& o) { ports.push_back(o.port); }); };
  {
    DoraNode node(&g_sends);
    std::string frame_id = "livox_frame";
    LddcDora lddc(kPointCloud2Msg, 0, kSourceRawLidar, kOutputToRos, 10.0, frame_id, &node);
    lddc.RegisterLds(&lds);
    lddc.SetExecutionOutputs(&streams, &outbox);
    lddc.StartPollThreads();
    lds.pcd_semaphore_.Signal();
    lds.imu_semaphore_.Signal();
    const auto deadline = std::chrono::steady_clock::now() + 1s;  // no start-up sleep: activation already waited
    while (ports.size() < 4 && std::chrono::steady_clock::now() < deadline) {
      take();
      std::this_thread::sleep_for(5ms);
    }
  }  // joins the poll threads
  take();
  EXPECT_EQ(g_sends.load(), sends);  // the main thread alone uses the Dora context
  std::sort(ports.begin(), ports.end());
  EXPECT_EQ(ports, (std::vector<std::string>{"imu", "imu_execution", "pointcloud", "pointcloud_execution"}));
}  // one cloud: the frame without receipts was dropped

TEST(LivoxPollPaths, LegacyPollThreadsSendThemselves) {  // so the counter above would have seen a send
  static Lds lds(10.0, kSourceRawLidar);
  queue_lidar_data(lds);
  const int sends = g_sends.load();
  {
    DoraNode node(&g_sends);
    std::string frame_id = "livox_frame";
    LddcDora lddc(kPointCloud2Msg, 0, kSourceRawLidar, kOutputToRos, 10.0, frame_id, &node);
    lddc.RegisterLds(&lds);
    lddc.StartPollThreads();
    const auto deadline = std::chrono::steady_clock::now() + 6s;  // after the legacy 3 s start-up sleep
    while (g_sends.load() < sends + 3 && std::chrono::steady_clock::now() < deadline) {
      lds.pcd_semaphore_.Signal();
      lds.imu_semaphore_.Signal();
      std::this_thread::sleep_for(10ms);
    }
  }
  EXPECT_EQ(g_sends.load(), sends + 3);  // two clouds (legacy has no receipts to check) and the IMU sample
}
