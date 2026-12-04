#include <gtest/gtest.h>
#include "execution_source.h"
#include "execution_source.hpp"
#include "point_cloud_format.hpp"
#include "source_fixtures.hpp"
#include <fstream>
#include "execution_outbox.hpp"
#include <thread>
using namespace dora_nav::source;
static SourceConfig config() {
  SourceConfig c;c.source_id="imu";c.source_instance="i1";c.boot_id="boot";c.simulated=true;
  c.config_revision="test";c.frame="imu";c.sample_delay_bound_ns=10;c.clock_step_bound_ns=5;
  c.mapping={"host-realtime","boot",0,0,0,UINT64_MAX,true};return c;
}
TEST(WitExecution,SameObservationTwoOutputs) {
  wit::ImuSample sample;sample.gyr[0]=1;sample.gyr[1]=2;sample.gyr[2]=3;
  wit::PollTiming timing{100,120,220,"test",200};
  auto a=wit::imuWithBasis(sample,timing,config(),9007199254740993ULL);
  auto b=wit::makeExecutionSample(sample,timing,config(),9007199254740993ULL);
  EXPECT_EQ(a["basis"]["seq"],b["seq"]); EXPECT_EQ(a["source_timestamp"],b["source_timestamp"]);
  EXPECT_EQ(b["source_timestamp"]["value_ns"],"105"); EXPECT_EQ(b["source_timestamp"]["uncertainty_ns"],"15");
  EXPECT_EQ(b["angular_velocity"],(Json{{"x",1.0},{"y",2.0},{"z",3.0}}));EXPECT_EQ(b["valid"],true);
  std::ofstream out(NAV_IMU_VECTOR);out<<b.dump(2)<<"\n";ASSERT_TRUE(out);
}
TEST(WitExecution,UnknownSampleDelay) {
  auto c=config();c.sample_delay_bound_ns.reset();
  auto out=wit::makeExecutionSample({}, {100,120,220,"test",200},c,1);
  EXPECT_EQ(out["valid"],false);EXPECT_TRUE(out["source_timestamp"].is_null());
}
TEST(WitExecution,ClockStep) {
  EXPECT_EQ(wit::makeExecutionSample({}, {100,120,500,"test",200},config(),1)["valid"],false);
  EXPECT_EQ(wit::makeExecutionSample({}, {100,120,220,"other",200},config(),1)["valid"],false);
}
TEST(WitExecution,NonfiniteFieldsInvalidateBothOutputs) {
  wit::ImuSample sample;sample.acc[0]=NAN;
  wit::PollTiming timing{100,120,220,"test",200};
  EXPECT_EQ(wit::imuWithBasis(sample,timing,config(),1)["valid"],false);
  EXPECT_EQ(wit::makeExecutionSample(sample,timing,config(),1)["valid"],false);
}
static rslidar_dora::CaptureIdentity capture() {
  auto c=config();c.source_id="lidar";
  return {c,1,123,1,false,false,"capture.pcap"};
}
TEST(LidarExecution,HostVsDeviceClock) {
  auto c=capture();rslidar_dora::ScanTimeRange range{1.0,1.01,true};
  auto b=rslidar_dora::makeCloudBasis(c,range,c.config);ASSERT_TRUE(b.valid);
  c.use_lidar_clock=true;EXPECT_FALSE(rslidar_dora::makeCloudBasis(c,range,c.config).valid);
  c.config.mapping.input_domain="device";EXPECT_TRUE(rslidar_dora::makeCloudBasis(c,range,c.config).valid);
}
TEST(LidarExecution,ScanRangeIncludesOffsets) {
  struct Point {double timestamp;};std::vector<Point> points{{1.02},{1.0},{1.01}};
  auto r=rslidar_dora::scanTimeRange(points);EXPECT_DOUBLE_EQ(r.first_seconds,1.0);EXPECT_DOUBLE_EQ(r.last_seconds,1.02);
  auto c=capture();auto b=rslidar_dora::makeCloudBasis(c,r,c.config);ASSERT_TRUE(b.valid);
  EXPECT_LE(lower(*b.source_timestamp),1000000000ULL);EXPECT_GE(upper(*b.source_timestamp),1020000000ULL);
}
TEST(LidarExecution,PcapIsSimulated) {
  auto c=capture();c.src_type=3;c.config.simulated=false;
  auto b=rslidar_dora::makeCloudBasis(c,{1.0,1.01,true},c.config);EXPECT_TRUE(b.simulated);EXPECT_FALSE(b.valid);
  c.config.simulated=true;c.config.mapping.input_domain="pcap";
  EXPECT_TRUE(rslidar_dora::makeCloudBasis(c,{1.0,1.01,true},c.config).valid);
}
TEST(LidarExecution,DelayedSenderDoesNotRestamp) {
  auto c=capture();auto a=rslidar_dora::makeCloudBasis(c,{1.0,1.01,true},c.config);
  c.capture_mono_ns+=100000000000ULL;
  auto b=rslidar_dora::makeCloudBasis(c,{1.0,1.01,true},c.config);
  ASSERT_TRUE(a.source_timestamp);ASSERT_TRUE(b.source_timestamp);
  EXPECT_EQ(encode_time(*a.source_timestamp),encode_time(*b.source_timestamp));
}
TEST(LidarExecution,PooledObjectReuseKeepsIdentity) {
  struct Cloud {int payload=1;};auto msg=std::make_shared<Cloud>();
  auto first=rslidar_dora::captureCloud(msg,capture());
  auto second_context=capture();second_context.seq=2;
  auto old_basis=rslidar_dora::makeCloudBasis(first.capture,{1.0,1.01,true},first.capture.config);
  // Destination must copy serialized bytes before returning to the pool.
  std::string raw(28,'\0');raw[8]=1;
  auto serialized=wrap_cloud("XYZI","body",old_basis,raw);
  msg->payload=2;auto second=rslidar_dora::captureCloud(msg,second_context);
  EXPECT_EQ(first.capture.seq,1);EXPECT_EQ(second.capture.seq,2);
  auto owned=unwrap_cloud({serialized.data(),serialized.size()},1024);EXPECT_EQ(owned.basis.seq,1);EXPECT_EQ(owned.raw,raw);
}
TEST(LidarExecution,SourceModePropagated) {
  auto c=capture();c.ts_first_point=true;c.use_lidar_clock=true;c.src_type=3;
  auto paired=rslidar_dora::captureCloud(std::make_shared<int>(1),c);
  EXPECT_TRUE(paired.capture.ts_first_point);EXPECT_TRUE(paired.capture.use_lidar_clock);
  EXPECT_EQ(paired.capture.src_type,3);EXPECT_EQ(paired.capture.pcap_path,"capture.pcap");
}
TEST(LidarExecution,OwnerThreadDrainsOutputs) {
  rslidar_dora::ExecutionOutbox queue(2);std::thread worker([&]{queue.push("cloud",{'A'});});worker.join();
  auto owner=std::this_thread::get_id();int sends=0;
  queue.flush([&](const auto& output){EXPECT_EQ(std::this_thread::get_id(),owner);EXPECT_EQ(output.data[0],'A');++sends;});
  EXPECT_EQ(sends,1);
}
TEST(LidarExecution,StoppedQueueRejectsLateOutput) {
  rslidar_dora::ExecutionOutbox queue(2);queue.push("cloud",{'A'});queue.stop();
  EXPECT_FALSE(queue.push("cloud",{'B'}));int sends=0;queue.flush([&](const auto&){++sends;});EXPECT_EQ(sends,0);
}
TEST(LidarExecution,OverflowDropsOldestNeverRestamps) {
  rslidar_dora::ExecutionOutbox queue(1);queue.push("cloud",{'A'});queue.push("cloud",{'B'});
  int sends=0;queue.flush([&](const auto& output){EXPECT_EQ(output.data[0],'B');++sends;});EXPECT_EQ(sends,1);
}
