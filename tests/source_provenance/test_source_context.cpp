#include <gtest/gtest.h>
#include <dora_nav/source_context.hpp>
#include "source_fixtures.hpp"
using namespace dora_nav::source;
TEST(SourceContext,PolicyIsExplicitAndBootBound) {
  Json j={{"bindings",{{"imu","i1"}}},{"roles",{{"imu",{{"max_age_ns","100"},{"max_gap_ns","40"}}}}}};
  auto p=parse_policy(j,"boot",true);EXPECT_TRUE(valid_at(fixture::leaf(),p,101));
  j["roles"]["imu"]["max_age_ns"]=100;EXPECT_THROW(parse_policy(j,"boot",true),std::exception);
}
TEST(SourceContext,MissingRoleAndUnknownBindingFail) {
  Json j={{"bindings",Json::object()},{"roles",{{"imu",{{"max_age_ns","100"},{"max_gap_ns","40"}}}}}};
  auto p=parse_policy(j,"boot",true);EXPECT_FALSE(valid_until(fixture::leaf(),p));
}
TEST(SourceContext,DisjointSegmentsStillCheckConnectingGap) {
  auto b=fixture::leaf(2,200);auto old=fixture::leaf(1,100);
  b.dependencies.insert(b.dependencies.begin(),old.dependencies.begin(),old.dependencies.end());
  b.source_timestamp=cover({*old.source_timestamp,*b.source_timestamp},"boot");
  auto p=fixture::policy();p.roles["imu"]={1000,40};
  EXPECT_FALSE(valid_until(b,p));
}
