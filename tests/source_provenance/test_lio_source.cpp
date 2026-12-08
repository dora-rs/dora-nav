#include <gtest/gtest.h>
#include "data_wrapper.h"
#include "measurement_basis.h"
#include "wire_format.h"
#include "source_fixtures.hpp"
using namespace dora_nav::source;
namespace {
SourceConfig output() {SourceConfig c;c.source_id="lio";c.source_instance="l1";c.boot_id="boot";c.config_revision="test";c.simulated=true;return c;}
SourcePolicy policy() {auto p=fixture::policy();p.bindings["lidar"]="d1";p.bindings["lio"]="l1";p.roles["scan"]={1000,40};return p;}
Basis imu_basis(uint64_t seq,uint64_t t) {return fixture::leaf(seq,t);}
Basis scan_basis(uint64_t seq,uint64_t lo,uint64_t hi) {auto c=output();c.source_id="lidar";c.source_instance="d1";return leaf_basis(c,seq,"scan",interval(lo,hi,"boot"),"");}
LI2Sup::IMUData imu(double t) {LI2Sup::IMUData d;d.secs=t;d.acc=BASIC::V3(0,0,1);return d;}
LI2Sup::LidarData lidar(double lo,double hi) {LI2Sup::LidarData d;d.start_time=lo;d.end_time=hi;d.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());d.pc->emplace_back(1.f,0.f,0.f,1.f,hi-lo);return d;}
}
TEST(LioExecution,SelectedImuRangeNotLatest) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());
  w.push_lidar(lidar(105,125),scan_basis(1,105,125));
  for(int i=0;i<4;++i)w.push_imu(imu(100+i*10),imu_basis(i+1,100+i*10));
  LI2Sup::MeasureGroup group;ASSERT_TRUE(w.sync_measure(group));ASSERT_EQ(group.imu.size(),3);
  EXPECT_EQ(group.imu[0].secs,100);EXPECT_EQ(group.imu[2].secs,120);EXPECT_EQ(w.imu_buffer_size(),1);
  const auto& selected=w.consumedMeasurements();ASSERT_EQ(selected.imu.size(),3);
  EXPECT_EQ(selected.imu.back()->seq,3);EXPECT_EQ(selected.lidar->seq,1);
}
TEST(LioExecution,ImuPredictionRetainsLastLidar) {
  LI2Sup::MeasurementBasisState state(output(),policy());
  LI2Sup::ConsumedMeasurementIds ids;ids.lidar=scan_basis(1,100,120);ids.imu={imu_basis(1,100),imu_basis(2,110),imu_basis(3,120)};
  auto group=state.selectForGroup(ids);ASSERT_TRUE(group.valid);state.acceptUpdate(group);
  LI2Sup::ConsumedMeasurementIds next;next.previous_boundary=imu_basis(3,120);next.imu={imu_basis(4,130)};
  auto prediction=state.recordPrediction(next);ASSERT_TRUE(prediction.valid);
  EXPECT_LE(lower(*prediction.source_timestamp),100);
  bool scan=false;for(const auto& d:prediction.dependencies)if(d.role=="scan")scan=true;EXPECT_TRUE(scan);
}
TEST(LioExecution,PredictionRetainsAllInterveningImu) {
  LI2Sup::MeasurementBasisState state(output(),policy());
  LI2Sup::ConsumedMeasurementIds ids;ids.lidar=scan_basis(1,100,120);ids.imu={imu_basis(1,100),imu_basis(2,110),imu_basis(3,120)};
  state.acceptUpdate(state.selectForGroup(ids));
  LI2Sup::ConsumedMeasurementIds next;next.previous_boundary=imu_basis(3,120);auto bad=imu_basis(4,130);bad.valid=false;next.imu={bad};
  EXPECT_FALSE(state.recordPrediction(next).valid);
  next.previous_boundary=bad;next.imu={imu_basis(5,140)};EXPECT_FALSE(state.recordPrediction(next).valid);
  next.previous_boundary=imu_basis(5,140);next.imu={imu_basis(6,150)};EXPECT_FALSE(state.recordPrediction(next).valid);
}
TEST(LioExecution,InitializationAndDroppedScanKeepPairing) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());LI2Sup::MeasureGroup group;
  w.push_lidar(lidar(105,125),scan_basis(1,105,125));
  for(int i=0;i<4;++i)w.push_imu(imu(100+i*10),imu_basis(i+1,100+i*10));
  ASSERT_TRUE(w.sync_measure(group)); // initialization consumes without publishing
  w.push_lidar(lidar(90,95),scan_basis(2,90,95));EXPECT_FALSE(w.sync_measure(group));
  w.push_lidar(lidar(125,135),scan_basis(3,125,135));w.push_imu(imu(140),imu_basis(5,140));
  ASSERT_TRUE(w.sync_measure(group));ASSERT_TRUE(w.consumedMeasurements().lidar);
  EXPECT_EQ(w.consumedMeasurements().lidar->seq,3);ASSERT_EQ(w.consumedMeasurements().imu.size(),1);
  EXPECT_EQ(w.consumedMeasurements().imu[0]->seq,4);
}
TEST(LioExecution,CloudAndOdomShareGroup) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());LI2Sup::MeasureGroup group;
  w.push_lidar(lidar(105,125),scan_basis(1,105,125));
  for(int i=0;i<4;++i)w.push_imu(imu(100+i*10),imu_basis(i+1,100+i*10));ASSERT_TRUE(w.sync_measure(group));
  Json odom,cloud;
  w.on_odom_source=[&](double,const Eigen::Vector3d&,const Eigen::Quaterniond&,const Eigen::Vector3d&,const Basis& b){odom=encode_basis(b);};
  w.on_cloud_body_source=[&](const BASIC::CloudPtr&,double,const Basis& b){cloud=encode_basis(b);};
  LI2Sup::g_odom_robo=BASIC::SE3(BASIC::M3(BASIC::M3::Identity()),BASIC::V3(BASIC::V3::Zero()));
  w.pub_odom(LI2Sup::NavState(120));BASIC::CloudPtr pc(new BASIC::PointCloudType());w.pub_cloud_world(pc,120);
  ASSERT_FALSE(odom.is_null());EXPECT_EQ(odom,cloud);
}
TEST(LioExecution,InvalidInputAndResetClearBasis) {
  LI2Sup::MeasurementBasisState state(output(),policy());LI2Sup::ConsumedMeasurementIds ids;
  ids.lidar=scan_basis(1,100,120);ids.imu={std::nullopt};EXPECT_FALSE(state.selectForGroup(ids).valid);
  ids.imu={imu_basis(1,100)};state.acceptUpdate(state.selectForGroup(ids));state.reset();
  EXPECT_FALSE(state.recordPrediction(ids).valid);
}
TEST(LioExecution,PredictionSummaryStaysBounded) {
  LI2Sup::MeasurementBasisState state(output(),policy());LI2Sup::ConsumedMeasurementIds ids;
  ids.lidar=scan_basis(1,100,120);ids.imu={imu_basis(1,100),imu_basis(2,110),imu_basis(3,120)};
  state.acceptUpdate(state.selectForGroup(ids));
  for(uint64_t seq=4;seq<=80;++seq) {
    LI2Sup::ConsumedMeasurementIds next;next.previous_boundary=imu_basis(seq-1,90+(seq-1)*10);next.imu={imu_basis(seq,90+seq*10)};
    auto b=state.recordPrediction(next);ASSERT_TRUE(b.valid)<<seq;EXPECT_LE(b.dependencies.size(),3);
  }
}
TEST(LioExecution,WireCarriesImmutableBasisAndRejectsNonfinite) {
  auto b=imu_basis(1,100);
  auto value=super_lio_dora::odomWithBasis(1,2,Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),"odom","base",b);
  EXPECT_EQ(value.at("basis"),encode_basis(b));EXPECT_EQ(value.at("source_timestamp"),encode_time(*b.source_timestamp));
  value=super_lio_dora::odomWithBasis(1,2,Eigen::Vector3d(NAN,0,0),Eigen::Quaterniond::Identity(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),"odom","base",b);
  EXPECT_EQ(value.at("valid"),false);
}

TEST(LioExecution,ActualFilterBoundaryAndPredictionFailure) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());
  LI2Sup::ESKF::Ptr k(new LI2Sup::ESKF());w.setESKF(k);k->init_=true;
  LI2Sup::g_odom_robo=BASIC::SE3(BASIC::M3(BASIC::M3::Identity()),BASIC::V3(BASIC::V3::Zero()));
  LI2Sup::MeasureGroup g;std::vector<Basis> outputs,predictions;
  w.on_odom_source=[&](double,const Eigen::Vector3d&,const Eigen::Quaterniond&,const Eigen::Vector3d&,const Basis& b){outputs.push_back(b);};
  w.on_imu_odom_source=[&](double,const LI2Sup::DynamicState&,const Eigen::Vector3d&,const Eigen::Vector3d&,const Basis& b){predictions.push_back(b);};
  w.on_source_invalid=[&](const Basis& b){predictions.push_back(b);};
  w.push_lidar(lidar(.105,.125),scan_basis(1,105,125));
  for(int i=0;i<4;++i)w.push_imu(imu(.100+i*.010),imu_basis(i+1,100+i*10));
  ASSERT_TRUE(w.sync_measure(g));k->SetObsTime(.125);for(const auto& i:g.imu)k->Predict(i);w.pub_odom(k->GetNavState());
  ASSERT_EQ(outputs.size(),1);EXPECT_FALSE(outputs.back().valid);
  w.push_lidar(lidar(.125,.145),scan_basis(2,125,145));w.push_imu(imu(.140),imu_basis(5,140));w.push_imu(imu(.150),imu_basis(6,150));
  ASSERT_TRUE(w.sync_measure(g));k->SetObsTime(.145);for(const auto& i:g.imu)k->Predict(i);w.pub_odom(k->GetNavState());
  ASSERT_EQ(outputs.size(),2);EXPECT_TRUE(outputs.back().valid);
  w.push_imu(imu(.160),imu_basis(7,160));ASSERT_FALSE(predictions.empty());EXPECT_TRUE(predictions.back().valid);
  auto bad=imu_basis(8,170);bad.valid=false;w.push_imu(imu(.170),bad);EXPECT_FALSE(predictions.back().valid);
  w.push_imu(imu(.180),imu_basis(9,180));EXPECT_FALSE(predictions.back().valid);
}
TEST(LioExecution,InitializedStateIsNotProofOfPrivateImuBoundary) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());LI2Sup::ESKF::Ptr k(new LI2Sup::ESKF());w.setESKF(k);
  w.push_lidar(lidar(.105,.125),scan_basis(1,105,125));
  for(int i=0;i<4;++i)w.push_imu(imu(.100+i*.010),imu_basis(i+1,100+i*10));
  LI2Sup::MeasureGroup g;ASSERT_TRUE(w.sync_measure(g));
  // kf_init sets X.timestamp without setting the private last_imu_ sample.
  auto x=k->GetSysState();x.timestamp=g.imu.back().secs;k->SetX(x);
  w.push_lidar(lidar(.125,.145),scan_basis(2,125,145));w.push_imu(imu(.140),imu_basis(5,140));w.push_imu(imu(.150),imu_basis(6,150));
  ASSERT_TRUE(w.sync_measure(g));Basis published;
  w.on_odom_source=[&](double,const Eigen::Vector3d&,const Eigen::Quaterniond&,const Eigen::Vector3d&,const Basis& b){published=b;};
  w.pub_odom(k->GetNavState());EXPECT_FALSE(published.valid);
}
TEST(LioExecution,ConflictingInstanceNeverEntersFilterOrRecoversWithoutBinding) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());w.push_imu(imu(.1),imu_basis(1,100));
  auto alien=imu_basis(2,110);alien.source_instance="alien";w.push_imu(imu(.11),alien);
  EXPECT_EQ(w.imu_buffer_size(),0);w.push_imu(imu(.12),imu_basis(2,120));EXPECT_EQ(w.imu_buffer_size(),0);
}
TEST(LioExecution,InvalidSampleDoesNotEnterNumericQueue) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());auto b=imu_basis(1,100);b.valid=false;
  w.push_imu(imu(.1),b);EXPECT_EQ(w.imu_buffer_size(),0);
}

TEST(LioExecution,MalformedHighSequenceRetiresQueuedWork) {
  LI2Sup::DataWrapper w;w.configureSource(output(),policy());w.push_imu(imu(.1),imu_basis(10,100));
  auto malformed=Json{{"basis",encode_basis(imu_basis(12,120))}};malformed["basis"]["source_timestamp"]=false;
  w.rejectSource("imu",malformed.dump());w.push_imu(imu(.11),imu_basis(11,110));EXPECT_EQ(w.imu_buffer_size(),0);
  w.push_imu(imu(.13),imu_basis(13,130));EXPECT_EQ(w.imu_buffer_size(),1);
}
TEST(LioExecution,OddNanosecondImuStampsKeepTheGroupValid) {
  // P4B shakedown: real IMU stamps are arbitrary ns; the merged IMU envelope drifted below the group basis and
  // super_lio published 'consumption_policy' for ~95% of scans.
  LI2Sup::MeasurementBasisState state(output(),policy());
  LI2Sup::ConsumedMeasurementIds ids;ids.previous_boundary=imu_basis(1,101);ids.imu={imu_basis(2,108),imu_basis(3,117),imu_basis(4,126)};
  ids.lidar=scan_basis(1,110,126);
  auto group=state.selectForGroup(ids);ASSERT_TRUE(group.valid)<<group.reason;
  for(const auto& d:group.dependencies)EXPECT_TRUE(contains(*group.source_timestamp,d.source_timestamp))<<d.role;
  EXPECT_EQ(upper(*group.source_timestamp),126u);
}
