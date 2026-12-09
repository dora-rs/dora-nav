// Offline and synthetic: the Livox Mid-360 /2 source (one bound node, the lidar and its built-in IMU) without the Livox
// SDK, a lidar or a network (Tracer Mini plan T2). Consumer checks use the estimators' own ingress parsers.
#include <gtest/gtest.h>
#include <dora_nav/source_ingress.hpp>
#include "execution_source.hpp"
#include "point_cloud_format.hpp"
#include <cmath>
#include <thread>
using namespace dora_nav::source;
using livox_dora::ImuReading;using livox_dora::Output;using livox_dora::ReceiptSpan;using livox_dora::SourceStreams;

static SourceConfig leaf() {
  SourceConfig c;c.source_id="livox";c.source_instance="i1";c.boot_id="boot";c.simulated=true;
  c.config_revision="test";c.frame="livox_frame";c.sample_delay_bound_ns=1000;c.clock_step_bound_ns=0;
  c.mapping={"mono","boot",0,0,0,UINT64_MAX,true};return c;
}
static const std::vector<std::string> kIds{"livox","livox_imu"};
static ImuReading reading() {ImuReading r;r.gyro={0.1,-0.2,0.3};r.accel_g={0.01,-0.02,0.98};r.algorithm_time_s=1700000000.5;return r;}
struct Point {float x,y,z,intensity;uint8_t tag,line;uint64_t offset_time;};
static std::vector<char> mid360() {std::vector<Point> p{{1,2,3,4,0,1,100},{5,6,7,8,0,2,200}};return livox_dora::serializeMid360(1,100,0,p);}
static ReceiptSpan span(uint64_t a,uint64_t b) {ReceiptSpan r;r.add(b);r.add(a);return r;}
static const Output& port(const std::vector<Output>& out,const std::string& name) {
  for(const auto& o:out)if(o.port==name)return o;
  throw std::out_of_range(name);
}
static Json json(const Output& o) {return Json::parse(std::string(o.data.begin(),o.data.end()));}
static std::vector<std::string> ports(const std::vector<Output>& out) {std::vector<std::string> p;for(const auto& o:out)p.push_back(o.port);return p;}

TEST(LivoxSource,TwoSourcesOfOneBoundNode) {
  SourceStreams ok(leaf(),kIds);
  for(const auto& ids:std::vector<std::vector<std::string>>{{"livox"},{"livox","livox_imu","x"},{"other","livox_imu"},{"livox","livox"}})
    EXPECT_THROW(SourceStreams(leaf(),ids),std::invalid_argument);
}

TEST(LivoxSource,NothingBeforeActivation) {
  SourceStreams s(leaf(),kIds);
  EXPECT_TRUE(s.imu(reading(),5000).empty());EXPECT_TRUE(s.cloud(span(4000,6000),"MID360",mid360()).empty());
  s.activate(5000);
  EXPECT_TRUE(s.imu(reading(),4999).empty());
  EXPECT_TRUE(s.cloud(span(4999,6000),"MID360",mid360()).empty());     // a frame that began before activation
  EXPECT_TRUE(s.cloud(ReceiptSpan{},"MID360",mid360()).empty());         // a frame that cannot be placed after it
  auto imu=s.imu(reading(),5000);auto cloud=s.cloud(span(5000,6000),"MID360",mid360());
  EXPECT_EQ(json(port(imu,"imu"))["basis"]["seq"],"1");                  // dropped data used no sequence number
  EXPECT_EQ(unwrap_cloud({port(cloud,"pointcloud_execution").data.data(),port(cloud,"pointcloud_execution").data.size()},1<<20).basis.seq,1u);
  EXPECT_THROW(s.activate(6000),std::logic_error);
}

TEST(LivoxSource,ImuIsOneObservationOnTwoOutputs) {
  SourceStreams s(leaf(),kIds);s.activate(0);
  const auto out=s.imu(reading(),5000);
  EXPECT_EQ(ports(out),(std::vector<std::string>{"imu","imu_execution"}));
  const auto imu=json(port(out,"imu")),execution=json(port(out,"imu_execution"));
  const auto b=parse_imu_source(imu,"livox_frame");                       // as Super-LIO / HDL admit it
  ASSERT_TRUE(b.valid);EXPECT_EQ(b.source_id,"livox_imu");EXPECT_EQ(b.source_instance,"i1");EXPECT_EQ(b.seq,1u);
  EXPECT_EQ(lower(*b.source_timestamp),4000u);EXPECT_EQ(upper(*b.source_timestamp),5000u);   // receipt - sample delay
  std::set<std::string> keys;for(auto it=execution.begin();it!=execution.end();++it)keys.insert(it.key());
  EXPECT_EQ(keys,(std::set<std::string>{"source_id","source_instance","seq","source_timestamp","simulated","valid","frame",
                                        "angular_velocity_unit","angular_velocity"}));         // WIT's imu_execution fields
  EXPECT_EQ(execution["source_id"],"livox_imu");EXPECT_EQ(execution["seq"],"1");EXPECT_EQ(execution["valid"],true);
  EXPECT_EQ(execution["source_timestamp"],imu["source_timestamp"]);EXPECT_EQ(execution["frame"],"livox_frame");
  EXPECT_EQ(execution["angular_velocity_unit"],"rad/s");
  EXPECT_EQ(execution["angular_velocity"],(Json{{"x",0.1},{"y",-0.2},{"z",0.3}}));
}

TEST(LivoxSource,ImuKeepsTheLegacyJsonWithAccelerationInG) {
  const auto legacy=livox_dora::imu_json(reading(),"livox_frame");
  EXPECT_EQ(legacy.dump(),Json::parse(R"({"header":{"frame_id":"livox_frame","timestamp":1700000000.5},
    "angular_velocity":{"x":0.1,"y":-0.2,"z":0.3},"linear_acceleration":{"x":0.01,"y":-0.02,"z":0.98}})").dump());
  SourceStreams s(leaf(),kIds);s.activate(0);
  auto imu=json(port(s.imu(reading(),5000),"imu"));
  for(auto k:{"basis","source_id","source_timestamp","valid","simulated"})imu.erase(k);
  EXPECT_EQ(imu,legacy);                                                   // in g, as hdl's imu_accel_unit: g expects
}

TEST(LivoxSource,ReceiptClockMustBeDeclaredAndVerified) {
  std::vector<SourceConfig> bad(6,leaf());
  bad[0].sample_delay_bound_ns.reset();bad[1].mapping.verified=false;bad[2].mapping.input_domain="host-realtime";
  bad[3].mapping.offset_ns=5;bad[4].mapping.valid_upper_ns=4999;bad[5].mapping.output_domain="other";
  for(const auto& c:bad) {
    SourceStreams s(c,kIds);s.activate(0);
    const auto first=s.imu(reading(),5000),second=s.imu(reading(),6000);
    const auto imu=json(port(first,"imu")),execution=json(port(first,"imu_execution"));
    EXPECT_EQ(imu["valid"],false);EXPECT_TRUE(imu["source_timestamp"].is_null());
    EXPECT_EQ(execution["valid"],false);EXPECT_TRUE(execution["source_timestamp"].is_null());
    EXPECT_EQ(json(port(second,"imu_execution"))["seq"],"2");               // an invalid sample still advances
    auto cloud=s.cloud(span(5000,6000),"MID360",mid360());
    EXPECT_FALSE(unwrap_cloud({port(cloud,"pointcloud_execution").data.data(),port(cloud,"pointcloud_execution").data.size()},1<<20).basis.valid);
  }
}

TEST(LivoxSource,NonfiniteImuInvalidatesBoth) {
  for(int axis=0;axis<6;++axis) {
    auto r=reading();(axis<3?r.gyro[axis]:r.accel_g[axis-3])=NAN;
    SourceStreams s(leaf(),kIds);s.activate(0);const auto out=s.imu(r,5000);
    EXPECT_EQ(json(port(out,"imu"))["valid"],false);EXPECT_EQ(json(port(out,"imu_execution"))["valid"],false);
  }
}

TEST(LivoxSource,CloudCoversItsPacketReceipts) {
  SourceStreams s(leaf(),kIds);s.activate(0);const auto raw=mid360();
  const auto out=s.cloud(span(3000,9000),"MID360",raw);
  EXPECT_EQ(ports(out),(std::vector<std::string>{"pointcloud","pointcloud_execution"}));
  EXPECT_EQ(port(out,"pointcloud").data,raw);                              // the legacy bytes, unchanged
  const auto& wire=port(out,"pointcloud_execution").data;
  const auto packet=parse_cloud_source({wire.data(),wire.size()},"MID360","livox_frame");
  ASSERT_TRUE(packet.basis.valid);EXPECT_EQ(packet.basis.source_id,"livox");EXPECT_EQ(packet.basis.seq,1u);
  EXPECT_EQ(lower(*packet.basis.source_timestamp),2000u);EXPECT_EQ(upper(*packet.basis.source_timestamp),9000u);
  EXPECT_EQ(packet.raw,std::string(raw.begin(),raw.end()));
}

TEST(LivoxSource,MappingUncertaintyWidensBothEnds) {
  auto c=leaf();c.mapping.uncertainty_ns=100;SourceStreams s(c,kIds);s.activate(0);
  const auto out=s.cloud(span(3000,9000),"MID360",mid360());const auto& wire=port(out,"pointcloud_execution").data;
  const auto b=unwrap_cloud({wire.data(),wire.size()},1<<20).basis;
  EXPECT_EQ(lower(*b.source_timestamp),1900u);EXPECT_EQ(upper(*b.source_timestamp),9100u);
  SourceStreams early(leaf(),kIds);early.activate(0);                      // delay bound reaches below boot: unknown
  EXPECT_FALSE(json(port(early.imu(reading(),999),"imu"))["valid"]);
}

TEST(LivoxSource,StreamsKeepSeparateSequences) {
  SourceStreams s(leaf(),kIds);s.activate(0);
  for(uint64_t t:{5000,5100})s.imu(reading(),t);
  const auto cloud=s.cloud(span(5000,6000),"MID360",mid360());const auto imu=s.imu(reading(),6100);
  EXPECT_EQ(json(port(imu,"imu_execution"))["seq"],"3");
  const auto& wire=port(cloud,"pointcloud_execution").data;EXPECT_EQ(unwrap_cloud({wire.data(),wire.size()},1<<20).basis.seq,1u);
}

TEST(LivoxSource,ReceiptSpanIsTheEarliestAndLatestReceipt) {
  ReceiptSpan r;EXPECT_FALSE(r.known);
  for(uint64_t t:{5,3,9,4})r.add(t);
  EXPECT_TRUE(r.known);EXPECT_EQ(r.first_ns,3u);EXPECT_EQ(r.last_ns,9u);
  EXPECT_GT(livox_dora::receipt_now_ns(),0u);
}

TEST(LivoxSource,OwnerThreadDrainsTheOutbox) {
  livox_dora::ExecutionOutbox queue(2);std::thread worker([&]{queue.push({"imu",{'A'}});});worker.join();
  const auto owner=std::this_thread::get_id();int sends=0;
  queue.flush([&](const Output& o){EXPECT_EQ(std::this_thread::get_id(),owner);EXPECT_EQ(o.data[0],'A');++sends;});
  EXPECT_EQ(sends,1);
}

TEST(LivoxSource,OutboxOverflowDropsTheOldestAndStopRefusesLateOutput) {
  livox_dora::ExecutionOutbox queue(1);queue.push({"imu",{'A'}});queue.push({"imu",{'B'}});
  int sends=0;queue.flush([&](const Output& o){EXPECT_EQ(o.data[0],'B');++sends;});EXPECT_EQ(sends,1);
  queue.stop();EXPECT_FALSE(queue.push({"imu",{'C'}}));queue.flush([&](const Output&){++sends;});EXPECT_EQ(sends,1);
  EXPECT_THROW(livox_dora::ExecutionOutbox(0),std::invalid_argument);
}
