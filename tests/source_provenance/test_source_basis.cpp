#include <gtest/gtest.h>
#include <dora_nav/source_derive.hpp>
#include "source_fixtures.hpp"
#include <limits>
#include <fstream>
using namespace dora_nav::source;
using namespace fixture;
TEST(SourceBasis,Cover) {
  auto t=cover({stamp(100,2),stamp(120,3)},"boot"); ASSERT_TRUE(t);
  EXPECT_EQ(t->value_ns,110); EXPECT_EQ(t->uncertainty_ns,13);
}
TEST(SourceBasis,CoverRejectsMixedDomains) {
  EXPECT_FALSE(cover({stamp(100),{100,0,"other"}},"boot"));
}
TEST(SourceBasis,CoverRejectsWrongBoot) {
  EXPECT_FALSE(cover({stamp(100)},"other")); EXPECT_FALSE(cover({},"boot"));
  EXPECT_FALSE(cover({stamp(0,1)},"boot"));
  EXPECT_FALSE(cover({stamp(UINT64_MAX,1)},"boot"));
}
TEST(SourceBasis,WireRoundTrip) {
  auto b=leaf(9007199254740993ULL); auto j=encode_basis(b);
  EXPECT_EQ(j["seq"],"9007199254740993");
  EXPECT_EQ(parse_basis(j).seq,9007199254740993ULL);
  for(auto bad: {Json(true),Json(3),Json("01"),Json("18446744073709551616")}) {
    auto v=j; v["seq"]=bad; EXPECT_THROW(parse_basis(v),std::exception);
  }
  auto v=j; v["extra"]=true; EXPECT_THROW(parse_basis(v),std::exception);
  v=j; v["valid"]=1; EXPECT_THROW(parse_basis(v),std::exception);
}
TEST(SourceBasis,InvalidNewerCannotRestoreOld) {
  SourceTracker tracker("imu","i1"); auto b=leaf();
  EXPECT_EQ(tracker.observe(b,"A"),ObservationDecision::accepted);
  auto invalid=leaf(2); invalid.valid=false; invalid.source_timestamp.reset();
  EXPECT_EQ(tracker.observe(invalid,"B"),ObservationDecision::invalidate);
  EXPECT_EQ(tracker.observe(b,"A"),ObservationDecision::rejected);
  EXPECT_FALSE(tracker.usable());
}
TEST(SourceBasis,ConflictAndRestart) {
  SourceTracker t("imu","i1"); auto b=leaf();
  EXPECT_EQ(t.observe(b,"A"),ObservationDecision::accepted);
  EXPECT_EQ(t.observe(b,"B"),ObservationDecision::invalidate);
  EXPECT_FALSE(t.usable());
  EXPECT_NE(t.observe(b,"A"),ObservationDecision::accepted);
  auto changed=leaf(2); changed.source_instance="i2";
  EXPECT_EQ(t.observe(changed,"C"),ObservationDecision::invalidate);
  EXPECT_FALSE(t.usable());
  t.bind("imu","i2");
  EXPECT_EQ(t.observe(changed,"C"),ObservationDecision::accepted);
}
TEST(SourceBasis,HistoricalDependencyReuse) {
  auto b=leaf(5); SourceTracker t("imu","i1");
  EXPECT_EQ(t.observe(b,"current"),ObservationDecision::accepted);
  b.seq=6; // repeated historical measurement does not participate in stream ordering
  EXPECT_EQ(t.observe(b,"derived"),ObservationDecision::accepted);
  EXPECT_TRUE(valid_at(b,policy(),150));
}
TEST(SourceBasis,InternalGapProof) {
  auto a=summarize("imu","imu","i1",0,1,{stamp(0),stamp(10),stamp(90),stamp(100)});
  auto b=summarize("imu","imu","i1",0,1,{stamp(0),stamp(33),stamp(66),stamp(100)});
  ASSERT_TRUE(a); ASSERT_TRUE(b); EXPECT_EQ(a->max_gap_ns,80); EXPECT_EQ(b->max_gap_ns,34);
  auto p=policy(); p.roles["imu"].max_age_ns=200;
  auto value=leaf(); value.source_timestamp=stamp(50,50); value.dependencies={*a};
  EXPECT_FALSE(valid_at(value,p,150)); value.dependencies={*b}; EXPECT_TRUE(valid_at(value,p,150));
  auto next=summarize("imu","imu","i1",0,5,{stamp(180)});
  auto merged=merge_contiguous(*b,*next); ASSERT_TRUE(merged); EXPECT_EQ(merged->max_gap_ns,80);
  value.source_timestamp=stamp(90,90); value.dependencies={*merged}; EXPECT_FALSE(valid_at(value,p,190));
  next->first_seq=3; EXPECT_FALSE(merge_contiguous(*b,*next));
}
TEST(SourceBasis,FloatSecondsUncertainty) {
  ClockMapping m{"device","boot",0,0,0,UINT64_MAX,true};
  auto t=mapped_seconds_interval(9007199.254740993,m,0); ASSERT_TRUE(t);
  EXPECT_LE(lower(*t),9007199254740993ULL); EXPECT_GE(upper(*t),9007199254740993ULL);
  EXPECT_GT(t->uncertainty_ns,0);
  m.verified=false; EXPECT_FALSE(mapped_seconds_interval(1.0,m,0)); m.verified=true;
  EXPECT_FALSE(mapped_seconds_interval(1.0,m,std::nullopt));
  EXPECT_FALSE(mapped_seconds_interval(std::numeric_limits<double>::infinity(),m,0));
  EXPECT_FALSE(mapped_seconds_interval(18446744074.0,m,0));
  m.valid_lower_ns=1000000000; m.valid_upper_ns=1000000000;
  EXPECT_FALSE(mapped_seconds_interval(1.0,m,0));
}
TEST(SourceBasis,PerRoleDeadlines) {
  auto b=leaf(); b.source_timestamp=stamp(775,175);
  auto odom=summarize("odom","odom","o1",0,1,{stamp(950)});
  auto correction=summarize("correction","hdl","h1",0,1,{stamp(600)});
  b.dependencies={*odom,*correction}; auto p=policy();
  p.roles={{"odom",{100,0}},{"correction",{600,0}}};
  EXPECT_EQ(valid_until(b,p),1050); EXPECT_TRUE(valid_at(b,p,1000)); EXPECT_FALSE(valid_at(b,p,1050));
  b.dependencies[0]=*summarize("odom","odom","o1",0,1,{stamp(800)});
  EXPECT_FALSE(valid_at(b,p,1000));
}
TEST(SourceBasis,RejectMalformedCoverageAndBindings) {
  auto b=leaf(); auto p=policy();
  b.dependencies[0].complete=false; EXPECT_FALSE(valid_until(b,p));
  b=leaf(); b.dependencies[0].source_instance="unexpected"; EXPECT_FALSE(valid_until(b,p));
  b=leaf(); b.simulated=false; EXPECT_FALSE(valid_until(b,p));
  b=leaf(); b.source_timestamp=stamp(101); EXPECT_FALSE(valid_until(b,p));
  b=leaf(); b.dependencies.clear(); EXPECT_FALSE(valid_until(b,p));
  b=leaf(); b.source_timestamp=stamp(UINT64_MAX); b.dependencies[0].source_timestamp=stamp(UINT64_MAX);
  EXPECT_FALSE(valid_until(b,p));
}
TEST(ResetIdentity,StrictIdentityAndComparison) {
  auto a=parse_reset_ref({{"source_id","navcmd"},{"source_instance","n1"},{"seq","9007199254740993"}});
  auto b=a; EXPECT_TRUE(same_reset(a,b)); b.source_instance="n2"; EXPECT_FALSE(same_reset(a,b));
  EXPECT_THROW(parse_reset_ref({{"source_id","navcmd"},{"source_instance","n1"},{"seq",1}}),std::exception);
}
TEST(SourceBasis,SharedWireVectors) {
  std::ifstream input(NAV_SOURCE_VECTORS); ASSERT_TRUE(input);
  Json vectors;input>>vectors;
  for(const auto& c:vectors.at("cases")) {
    SCOPED_TRACE(c.at("name").get<std::string>());
    if(c.at("parse_ok")==true)EXPECT_NO_THROW(parse_basis(c.at("basis")));
    else EXPECT_THROW(parse_basis(c.at("basis")),std::exception);
  }
}
TEST(SourceBasis,ImpossibleGapSummaryRejected) {
  auto b=leaf();auto d=summarize("imu","imu","i1",0,1,{stamp(100),stamp(200)});
  ASSERT_TRUE(d);d->max_gap_ns=99;b.dependencies={*d};b.source_timestamp=stamp(150,50);
  EXPECT_THROW(parse_basis(encode_basis(b)),std::exception);
}
TEST(SourceBasis,LostSequenceClearsUsableState) {
  SourceTracker t("imu","i1");EXPECT_EQ(t.observe(leaf(1),"a"),ObservationDecision::accepted);
  EXPECT_EQ(t.observe(leaf(3),"c"),ObservationDecision::invalidate);EXPECT_FALSE(t.usable());
  EXPECT_EQ(t.observe(leaf(2),"b"),ObservationDecision::rejected);
  EXPECT_EQ(t.observe(leaf(4),"d"),ObservationDecision::accepted);
}
TEST(SourceBasis,DerivedBasisContainsMergedOddWidthDependencies) {
  // P4B shakedown: value +/- uncertainty widens an odd-width interval 1 ns at the bottom, so repeated merges drifted
  // the merged IMU envelope (101..126 -> 98..126) below the derived basis, which covered only the raw input times
  // (100..126); valid_until then rejected HDL's poses as 'dependency_policy'.
  SourceConfig hdl;hdl.source_id="hdl";hdl.source_instance="h1";hdl.boot_id="boot";hdl.config_revision="test";hdl.simulated=true;
  SourceConfig lidar=hdl;lidar.source_id="lidar";lidar.source_instance="d1";
  auto p=fixture::policy();p.bindings["lidar"]="d1";p.roles["scan"]={1000,40};
  const std::vector<Basis> in={leaf_basis(lidar,1,"scan",*interval(110,126,"boot"),""),fixture::leaf(1,101),fixture::leaf(2,108),fixture::leaf(3,117),fixture::leaf(4,126)};
  auto out=derive_basis(hdl,1,0,in,p);
  ASSERT_TRUE(out.valid)<<out.reason;
  for(const auto& d:out.dependencies)EXPECT_TRUE(contains(*out.source_timestamp,d.source_timestamp))<<d.role;
  EXPECT_EQ(upper(*out.source_timestamp),126u);
}
