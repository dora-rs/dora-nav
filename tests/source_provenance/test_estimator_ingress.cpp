#include <gtest/gtest.h>
#include <dora_nav/source_ingress.hpp>
#include "source_fixtures.hpp"
using namespace dora_nav::source;
namespace {
Json imu(){Json j={{"header",{{"frame_id","imu"},{"timestamp",1.}}},{"linear_acceleration",{{"x",0},{"y",0},{"z",1}}},{"angular_velocity",{{"x",0},{"y",0},{"z",0}}}};attach_basis(j,fixture::leaf());return j;}
}
TEST(EstimatorIngress,MirrorsAndFramesAreAdmissionRequirements) {
  auto j=imu();EXPECT_NO_THROW(parse_imu_source(j,"imu"));
  for(auto key:{"valid","simulated","source_id","source_timestamp"}){auto changed=j;changed[key]=nullptr;EXPECT_THROW(parse_imu_source(changed,"imu"),std::exception);}
  EXPECT_THROW(parse_imu_source(j,"other"),std::exception);
  j["linear_acceleration"]["z"]="1";EXPECT_THROW(parse_imu_source(j,"imu"),std::exception);
}
TEST(EstimatorIngress,MalformedHighSequenceCannotRestoreOlderInput) {
  SourceInputs inputs(fixture::policy());auto old=imu();old["basis"]["seq"]="10";
  EXPECT_EQ(inputs.observe("imu",parse_imu_source(old,"imu"),old.dump()),ObservationDecision::accepted);
  auto bad=old;bad["basis"]["seq"]="12";bad["basis"]["source_timestamp"]=false;inputs.reject("imu",bad.dump());
  old["basis"]["seq"]="11";EXPECT_NE(inputs.observe("imu",parse_imu_source(old,"imu"),old.dump()),ObservationDecision::accepted);
  old["basis"]["seq"]="13";EXPECT_EQ(inputs.observe("imu",parse_imu_source(old,"imu"),old.dump()),ObservationDecision::accepted);
}
TEST(EstimatorIngress,CloudFrameAndMalformedEnvelopeRetainHighWater) {
  std::string raw(12,'\0');auto b=fixture::leaf(10);auto bytes=wrap_cloud("XYZI","lidar",b,raw);
  EXPECT_NO_THROW(parse_cloud_source({bytes.data(),bytes.size()},"XYZI","lidar"));
  EXPECT_THROW(parse_cloud_source({bytes.data(),bytes.size()},"XYZI","other"),std::exception);
  SourceInputs inputs(fixture::policy());EXPECT_EQ(inputs.observe("cloud",b,"a"),ObservationDecision::accepted);
  b.seq=12;auto meta=Json{{"basis",encode_basis(b)},{"frame","lidar"},{"raw_format","XYZI"}};meta["basis"]["source_timestamp"]=false;
  auto text=meta.dump();std::string packet="DNAVSRC1";for(int i=0;i<4;++i)packet.push_back(char(text.size()>>(8*i)));packet+=text;packet+=raw;
  inputs.reject("cloud",packet);b.seq=11;EXPECT_NE(inputs.observe("cloud",b,"b"),ObservationDecision::accepted);
}
