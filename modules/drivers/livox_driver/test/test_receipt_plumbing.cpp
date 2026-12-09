// /2 source mode: the host receipt times ride with the data through the vendor pipeline (pub handler -> frame ->
// packet queue; the IMU queue). Synthetic packets only: no lidar, network or SDK start. Built when GTest is found.
#include <gtest/gtest.h>
#include <thread>
#include "comm/ldq.h"
#include "comm/lidar_imu_data_queue.h"
#include "comm/pub_handler.h"
#include "lds.h"
using namespace livox_ros;

static RawPacket packet(uint64_t receipt, uint64_t algorithm = 1000) {
  RawPacket p = {};
  p.lidar_type = LidarProtoType::kLivoxLidarType;
  p.handle = 1;
  p.data_type = kLivoxLidarCartesianCoordinateHighData;
  p.point_num = 2;
  p.point_interval = 10;
  p.time_stamp = algorithm;
  p.line_num = 4;
  p.receipt_mono_ns = receipt;
  p.raw_data.resize(2 * sizeof(LivoxLidarCartesianHighRawPoint));
  return p;
}

TEST(LivoxReceiptPlumbing, AFrameTakesTheReceiptsOfItsPackets) {
  LidarPubHandler handler;
  auto late = packet(300, 1250), early = packet(100);
  handler.PointCloudProcess(late);
  handler.PointCloudProcess(early);
  std::vector<PointXyzlt> points;
  livox_dora::ReceiptSpan receipt;
  handler.GetLidarPointClouds(points, receipt);
  EXPECT_EQ(points.size(), 4u);
  ASSERT_TRUE(receipt.known);
  EXPECT_EQ(receipt.first_ns, 100u);
  EXPECT_EQ(receipt.last_ns, 300u);
  EXPECT_EQ(receipt.offset_lo_ns, 900);  // packet time - receipt: the frame's algorithm clock against the host's
  EXPECT_EQ(receipt.offset_hi_ns, 950);
  handler.GetLidarPointClouds(points, receipt);  // the next frame starts afresh
  EXPECT_TRUE(points.empty());
  EXPECT_FALSE(receipt.known);
}

TEST(LivoxReceiptPlumbing, ThePacketQueueKeepsAFramesReceipt) {
  LidarDataQueue queue{};
  ASSERT_TRUE(InitQueue(&queue, 4));
  std::vector<PointXyzlt> points(3);
  PointPacket frame{};
  frame.points_num = 3;
  frame.points = points.data();
  livox_dora::ReceiptSpan receipt;
  receipt.add(7, 17);
  receipt.add(9, 20);
  QueuePushAny(&queue, reinterpret_cast<uint8_t*>(&frame), 5, receipt);
  StoragePacket out;
  ASSERT_TRUE(QueuePop(&queue, &out));
  EXPECT_EQ(out.points.size(), 3u);
  EXPECT_EQ(out.base_time, 5u);
  ASSERT_TRUE(out.receipt.known);
  EXPECT_EQ(out.receipt.first_ns, 7u);
  EXPECT_EQ(out.receipt.last_ns, 9u);
  EXPECT_EQ(out.receipt.offset_lo_ns, 10);
  EXPECT_EQ(out.receipt.offset_hi_ns, 11);
  DeInitQueue(&queue);
}

// The SDK's point thread pushes while a poll thread pops: a popped frame must be whole, its receipt included. On this
// Orin a racy queue (volatile indices) still passed this test; ThreadSanitizer, on this test or ldq.cpp alone, is
// what catches that (it reported the races before the indices became atomic).
TEST(LivoxReceiptPlumbing, ThePacketQueueHandsWholeFramesAcrossThreads) {
  LidarDataQueue queue{};
  ASSERT_TRUE(InitQueue(&queue, 8));
  constexpr uint64_t kFrames = 20000;
  std::thread producer([&] {
    std::vector<PointXyzlt> points(3);
    for (uint64_t i = 1; i <= kFrames;) {
      if (QueueIsFull(&queue)) continue;
      PointPacket frame{};
      frame.points_num = 1 + i % 3;
      frame.points = points.data();
      livox_dora::ReceiptSpan receipt;
      receipt.add(i, 2 * i);
      QueuePushAny(&queue, reinterpret_cast<uint8_t*>(&frame), i, receipt);
      ++i;
    }
  });
  uint64_t next = 1, torn = 0;
  while (next <= kFrames) {
    StoragePacket out;
    if (!QueuePop(&queue, &out)) continue;
    if (out.base_time != next || out.receipt.first_ns != next || out.receipt.offset_lo_ns != int64_t(next) ||
        out.points.size() != 1 + next % 3) ++torn;
    ++next;
  }
  producer.join();
  EXPECT_EQ(torn, 0u);
  DeInitQueue(&queue);
}

TEST(LivoxReceiptPlumbing, StoredFramesKeepTheirReceipt) {
  static Lds lds(10.0, kSourceRawLidar);  // static, like the driver's LdsLidar: its lidars start zeroed
  uint8_t index = 0;
  ASSERT_EQ(Lds::cache_index_.GetFreeIndex(kLivoxLidarType, 7, index), 0);
  std::vector<PointXyzlt> points(2);
  PointFrame frame{};
  frame.lidar_num = 1;
  frame.base_time[0] = 5;
  frame.lidar_point[0].handle = 7;
  frame.lidar_point[0].lidar_type = kLivoxLidarType;
  frame.lidar_point[0].points_num = 2;
  frame.lidar_point[0].points = points.data();
  livox_dora::ReceiptSpan receipt;
  receipt.add(11, 111);
  receipt.add(13, 116);
  frame.receipt[0] = receipt;
  lds.StoragePointData(&frame);
  StoragePacket out;
  ASSERT_TRUE(QueuePop(&lds.lidars_[index].data, &out));
  EXPECT_EQ(out.points.size(), 2u);
  ASSERT_TRUE(out.receipt.known);
  EXPECT_EQ(out.receipt.first_ns, 11u);
  EXPECT_EQ(out.receipt.last_ns, 13u);
  EXPECT_EQ(out.receipt.offset_hi_ns, 103);
}

TEST(LivoxReceiptPlumbing, TheImuQueueKeepsTheReceipt) {
  LidarImuDataQueue queue;
  ImuData in{};
  in.acc_z = 1.0f;
  in.receipt_mono_ns = 42;
  queue.Push(&in);
  ImuData out{};
  ASSERT_TRUE(queue.Pop(out));
  EXPECT_EQ(out.receipt_mono_ns, 42u);
  EXPECT_EQ(out.acc_z, 1.0f);
}
