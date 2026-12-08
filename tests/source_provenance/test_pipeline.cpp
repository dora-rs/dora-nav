#include <gtest/gtest.h>
#include <fstream>
#include <filesystem>
#include "pipeline_harness.hpp"
using namespace dora_nav::source;
TEST(SourcePipeline,SensorToState) {
  auto good=pipeline::run("SensorToState");
  ASSERT_TRUE(good.pose.at("valid").get<bool>());ASSERT_TRUE(good.trust.at("valid").get<bool>());
  ASSERT_EQ(good.status.at("state"),"SUCCEEDED");
  EXPECT_EQ(good.pose.at("source_timestamp").at("clock_domain"),"pipeline-boot");
  Json cases=Json::array();
  for(auto name:{"SensorToState","FrozenImu","FrozenCorrection","InternalGapPropagation","AllInputsAndTicksStop","OldResetResult","WrongMode","LargeTimestamp"})cases.push_back(pipeline::wire(name,pipeline::run(name)));
  std::filesystem::create_directories(std::filesystem::path(NAV_PIPELINE_ARTIFACT).parent_path());
  std::ofstream out(NAV_PIPELINE_ARTIFACT);out<<Json{{"schema","nav-source-pipeline/1"},{"synthetic_geometry",true},{"cases",cases}}.dump(2)<<"\n";ASSERT_TRUE(out);
}
TEST(SourcePipeline,FrozenImu){auto x=pipeline::run("FrozenImu");EXPECT_FALSE(x.trust.at("valid").get<bool>());EXPECT_NE(x.status.at("state"),"SUCCEEDED");}
TEST(SourcePipeline,FrozenCorrection){auto x=pipeline::run("FrozenCorrection");EXPECT_FALSE(x.trust.at("valid").get<bool>());EXPECT_NE(x.status.at("state"),"SUCCEEDED");}
TEST(SourcePipeline,InternalGapPropagation){auto x=pipeline::run("InternalGapPropagation");EXPECT_FALSE(x.trust.at("valid").get<bool>());EXPECT_NE(x.status.at("state"),"SUCCEEDED");}
TEST(SourcePipeline,AllInputsAndTicksStop){auto x=pipeline::run("AllInputsAndTicksStop");EXPECT_TRUE(x.pose.at("valid").get<bool>());EXPECT_NE(x.status.at("state"),"SUCCEEDED");}
TEST(SourcePipeline,OldResetResult){auto x=pipeline::run("OldResetResult");EXPECT_FALSE(x.trust.at("valid").get<bool>());EXPECT_NE(x.status.at("state"),"SUCCEEDED");}
TEST(SourcePipeline,WrongMode){auto x=pipeline::run("WrongMode");EXPECT_FALSE(x.trust.at("valid").get<bool>());EXPECT_NE(x.status.at("state"),"SUCCEEDED");}
TEST(SourcePipeline,LargeTimestamp){auto x=pipeline::run("LargeTimestamp");EXPECT_TRUE(x.trust.at("valid").get<bool>());EXPECT_EQ(x.status.at("state"),"SUCCEEDED");EXPECT_GT(parse_time(x.pose.at("source_timestamp")).value_ns,9007199254740992ULL);}
