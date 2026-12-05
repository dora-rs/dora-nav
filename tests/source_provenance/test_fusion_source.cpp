#include <gtest/gtest.h>
#include "pose_fuser.h"
#include "pose_json.h"
#include "trust_node_core.h"
#include "source_fixtures.hpp"
#include <limits>
using namespace dora_nav::source;
namespace {
ResetRef reset_ref(uint64_t n=1){return {"navcmd","n1",n};}
Basis observation(std::string source,std::string instance,uint64_t seq,uint64_t time,bool reset=false) {
  SourceConfig c;c.source_id=source;c.source_instance=instance;c.boot_id="boot";c.simulated=true;c.config_revision="test";
  auto b=leaf_basis(c,seq,"sample",fixture::stamp(time),"");if(reset)b.reset_ref=reset_ref();return b;
}
SourceContext fuser_context(){SourceContext c;c.output.source_id="fuser";c.output.source_instance="f1";c.output.boot_id="boot";c.output.config_revision="test";c.output.simulated=true;c.policy.boot_id="boot";c.policy.simulated=true;c.policy.bindings={{"odom","o1"},{"hdl","h1"},{"fuser","f1"},{"fuser.transform","f1"},{"navcmd","n1"}};for(auto r:{"odom.sample","correction.sample","alignment.sample"})c.policy.roles[r]={200,40};return c;}
SourceContext trust_context(){auto c=fuser_context();c.output.source_id="trust";c.output.source_instance="t1";c.policy.bindings["trust"]="t1";c.policy.bindings["cloud"]="c1";c.policy.bindings["transform"]="x1";c.policy.roles.clear();for(auto r:{"odom.sample","correction.sample","transform.sample","cloud.sample","robot_at_transform.sample"})c.policy.roles[r]={100,40};c.tick_timeout_ns=100;return c;}
Eigen::Isometry3d identity(){return Eigen::Isometry3d::Identity();}
struct Fusion {
  SourceContext context=fuser_context();pose_fuser::PoseFuser core;
  Fusion(){core.configureSource(context);core.onExecutionReset(reset_ref());}
  void odom(uint64_t seq,uint64_t t){core.onOdom(t*.001,identity(),observation("odom","o1",seq,t));}
};
struct Trust {
  SourceContext context=trust_context();loc_trust_dora::TrustNodeCore core{loc_trust_dora::TrustParams{1.,10.},[]{loc_trust_dora::LioParams p;p.require_scan=true;return p;}(),{}};
  uint64_t seq=0,time=0;
  Trust(){core.configureSource(context);core.onExecutionReset(reset_ref());core.onInitialPose(0);for(int i=0;i<30;++i)feed();}
  void feed(bool cloud=true,bool correction=true){++seq;time=100+seq*10;double t=seq*.1;core.onOdom(t,{0,0,0},observation("odom","o1",seq,time));if(cloud)core.onCloud(t,observation("cloud","c1",seq,time));if(correction){core.onMapPose(t,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq,time,true));core.onMapOdom(t,{0,0,0},observation("transform","x1",seq,time,true));}core.onTick(time);core.poll();}
  Basis status(uint64_t now=0){return core.executionStatus(now?now:time,context.policy);}
};
}
TEST(FuserExecution,CorrectionFreeze){Fusion f;f.odom(1,100);f.core.onMapPose(.1,identity(),observation("hdl","h1",1,100,true),"CORRECTED");auto out=f.core.onOdom(.2,identity(),observation("odom","o1",2,200));ASSERT_TRUE(out.map_base_basis);EXPECT_EQ(lower(*out.map_base_basis->source_timestamp),100);EXPECT_FALSE(valid_at(*out.map_base_basis,f.context.policy,301));f.core.validateOutput(out,301);EXPECT_FALSE(out.map_base_basis->valid);}
TEST(FuserExecution,InterpolationKeepsBothEndpoints){Fusion f;f.odom(1,100);f.odom(2,120);auto out=f.core.onMapPose(.11,identity(),observation("hdl","h1",1,110,true),"CORRECTED");ASSERT_TRUE(out.map_odom_basis);bool first=false,last=false;for(auto& d:out.map_odom_basis->dependencies)if(d.role=="alignment.sample"){first|=d.first_seq==1;last|=d.last_seq==2;}EXPECT_TRUE(first&&last);}
TEST(FuserExecution,PendingPoseKeepsOriginalBasis){Fusion f;f.odom(1,100);f.core.onMapPose(.11,identity(),observation("hdl","h1",1,110,true),"CORRECTED");auto out=f.core.onOdom(.12,identity(),observation("odom","o1",2,120));ASSERT_TRUE(out.map_odom_basis);for(auto& d:out.map_odom_basis->dependencies)if(d.role=="correction.sample")EXPECT_EQ(d.source_timestamp.value_ns,110);}
TEST(FuserExecution,RestartClearsTransform){Fusion f;f.odom(1,100);f.core.onMapPose(.1,identity(),observation("hdl","h1",1,100,true),"CORRECTED");auto out=f.core.onOdom(1.0,identity(),observation("odom","o1",2,1000));EXPECT_TRUE(out.reset);EXPECT_FALSE(out.map_base_basis&&out.map_base_basis->valid);}
TEST(FuserExecution,PreResetPendingCorrection){Fusion f;f.odom(1,100);f.core.onMapPose(.11,identity(),observation("hdl","h1",1,110,true),"CORRECTED");f.core.onExecutionReset(reset_ref(2));auto out=f.core.onOdom(.12,identity(),observation("odom","o1",2,120));EXPECT_FALSE(out.map_base_basis&&out.map_base_basis->valid);}
TEST(TrustExecution,NewOdomCannotRefreshOldCorrection){Trust t;ASSERT_TRUE(t.status().valid);for(int i=0;i<11;++i)t.feed(true,false);EXPECT_FALSE(t.status().valid);}
TEST(TrustExecution,AllInputsStop){Trust t;auto healthy=t.status();ASSERT_TRUE(healthy.valid);t.core.onTick(t.time+101);auto bad=t.status(t.time+101);EXPECT_FALSE(bad.valid);EXPECT_GT(bad.seq,healthy.seq);EXPECT_EQ(encode_time(*bad.source_timestamp),encode_time(*healthy.source_timestamp));EXPECT_EQ(t.status(t.time+102).seq,bad.seq);}
TEST(TrustExecution,NoTickNoExecutionValidity){Trust t;auto c=trust_context();loc_trust_dora::TrustNodeCore core{{},{},{}};core.configureSource(c);core.onExecutionReset(reset_ref());EXPECT_FALSE(core.executionStatus(100,c.policy).valid);}
TEST(TrustExecution,InvalidHigherSeqBlocksOldHealthy){Trust t;auto old=observation("odom","o1",t.seq,t.time);auto bad=observation("odom","o1",t.seq+1,t.time+10);bad.valid=false;t.core.onOdom(3.1,{0,0,0},bad);t.core.onOdom(3.,{0,0,0},old);EXPECT_FALSE(t.status().valid);}
TEST(TrustExecution,DerivedRateCannotHideInputGap){Trust t;auto b=observation("odom","o1",t.seq+1,t.time+10);auto d=*summarize("sample","odom","o1",0,1,{fixture::stamp(100),fixture::stamp(t.time+10)});b.dependencies={d};b.source_timestamp=d.source_timestamp;t.core.onOdom(3.1,{0,0,0},b);EXPECT_FALSE(t.status(t.time+10).valid);}
TEST(TrustExecution,PreResetHdlPoseAfterInitialpose){Trust t;t.core.onExecutionReset(reset_ref(2));t.core.onMapPose(3.1,"CORRECTED",.01,.4,4.,observation("hdl","h1",t.seq+1,t.time+10,true));EXPECT_FALSE(t.status().valid);}
TEST(TrustExecution,FrozenCloudDespiteFreshOdom){Trust t;ASSERT_TRUE(t.status().valid);for(int i=0;i<11;++i)t.feed(false,true);EXPECT_FALSE(t.status().valid);}
TEST(FuserExecution,WireMatchesFlatAndNestedPoseAndRejectsWrongFrame) {
  auto b=observation("fuser","f1",1,100,true);auto p=identity();p.translation().x()=2.;
  auto wire=pose_fuser::mapBaseWithBasis(.1,1,p,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),b);
  EXPECT_EQ(wire.at("x"),wire.at("pose").at("position").at("x"));EXPECT_EQ(wire.at("frame"),"map");
  EXPECT_EQ(wire.at("source_timestamp"),encode_time(*b.source_timestamp));
  EXPECT_NO_THROW(pose_fuser::parseSourcePose(wire,"map"));
  wire["header"]["frame_id"]="odom";EXPECT_THROW(pose_fuser::parseSourcePose(wire,"map"),std::exception);
}
TEST(FuserExecution,MalformedHigherSequenceBlocksUnseenOldCorrection) {
  Fusion f;auto invalid=observation("hdl","h1",5,150,true);Json packet={{"basis",encode_basis(invalid)}};
  f.core.rejectSourcePacket("correction",packet.dump());f.odom(1,100);
  auto out=f.core.onMapPose(.1,identity(),observation("hdl","h1",4,100,true),"CORRECTED");
  EXPECT_FALSE(out.map_odom_basis&&out.map_odom_basis->valid);
}
TEST(TrustExecution,TransformKeepsItsMatchedHistoricalOdom) {
  Trust t;const auto old_seq=t.seq,old_time=t.time;
  t.core.onOdom(3.1,{0,0,0},observation("odom","o1",old_seq+1,old_time+10));
  t.core.onMapOdom(3.0,{0,0,0},observation("transform","x1",old_seq+1,old_time+10,true));
  auto b=t.status(old_time+10);bool found=false;
  for(const auto& d:b.dependencies)if(d.role=="robot_at_transform.sample"){found=true;EXPECT_EQ(d.last_seq,old_seq);EXPECT_EQ(d.source_timestamp.value_ns,old_time);}
  EXPECT_TRUE(found);
}
TEST(FuserExecution,GenerationChangeRetiresOldAlignment) {
  Fusion f;f.odom(1,100);f.core.onMapPose(.1,identity(),observation("hdl","h1",1,100,true),"CORRECTED");
  auto b=observation("odom","o1",2,110);b.generation=1;auto changed=identity();changed.translation().x()=99;
  auto out=f.core.onOdom(.11,changed,b);f.core.validateOutput(out,110);
  EXPECT_TRUE(out.reset);EXPECT_FALSE(out.map_base_basis&&out.map_base_basis->valid);
  f.core.onMapPose(.11,identity(),observation("hdl","h1",2,110,true),"CORRECTED");
  b.seq=3;b.source_timestamp=fixture::stamp(120);b.dependencies=observation("odom","o1",3,120).dependencies;
  out=f.core.onOdom(.12,changed,b);ASSERT_TRUE(out.map_base);EXPECT_NEAR(out.map_base->translation().x(),0,1e-9);
}
TEST(TrustExecution,GenerationChangeCannotReuseOldHealthOrMatchedOdom) {
  Trust t;ASSERT_TRUE(t.status().valid);auto b=observation("odom","o1",t.seq+1,t.time+10);b.generation=1;
  t.core.onOdom(3.1,{99,0,0},b);EXPECT_FALSE(t.status(t.time+10).valid);EXPECT_GT(t.core.restarts(),0);
}
TEST(TrustExecution,UnsuccessfulMatchesRemainInHealthWindow) {
  Trust t;ASSERT_TRUE(t.status().valid);
  for(int i=0;i<9;++i){t.feed(true,false);auto b=observation("hdl","h1",t.seq,t.time,true);b.valid=false;
    t.core.onMapPose(t.seq*.1,"NOT_CONVERGED",{},.4,4,b);
    t.core.onMapOdom(t.seq*.1,{0,0,0},observation("transform","x1",t.seq,t.time,true));}
  t.feed();EXPECT_FALSE(t.status().valid);
  for(int i=0;i<12;++i)t.feed();EXPECT_TRUE(t.status().valid);
}
TEST(TrustExecution,MalformedCorrectionCannotKeepOldHealthyWindow) {
  Trust t;t.core.rejectSourcePacket("correction","{}");t.feed();EXPECT_FALSE(t.status().valid);
}
TEST(TrustExecution,MissingMatchSequenceCannotCarryHealthyWindow) {
  Trust t;ASSERT_TRUE(t.status().valid);
  for(int i=0;i<2;++i){t.feed(true,false);auto b=observation("hdl","h1",t.seq+100,t.time,true);
    t.core.onMapPose(t.seq*.1,"CORRECTED",.01,.4,4,b);
    t.core.onMapOdom(t.seq*.1,{0,0,0},observation("transform","x1",t.seq,t.time,true));}
  EXPECT_FALSE(t.status().valid);
}
// Orin P4A shakedown 3 curve: pose_fuser built map_odom from odom N, but loc_trust's Dora
// inputs delivered that transform 5 ms before odom N. Matching only the odoms already
// buffered left robot_at_transform empty (incomplete_localization) and the gate fenced the
// route. A transform whose odom can still arrive waits for it; the match rule is unchanged.
namespace {
auto role(const Basis& b,const std::string& name)->decltype(&b.dependencies.front()){
  for(const auto& d:b.dependencies)if(d.role==name)return &d;
  return nullptr;
}
}
TEST(TrustExecution,TransformBeforeItsOdomWaitsForTheMatch) {
  Trust t;ASSERT_TRUE(t.status().valid);
  const uint64_t seq=t.seq+1,time=t.time+10;const double at=seq*.1;
  t.core.onMapPose(at,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq,time,true));
  t.core.onMapOdom(at,{0,0,0},observation("transform","x1",seq,time,true));
  t.core.onTick(time);
  auto held=t.status(time);
  EXPECT_TRUE(held.valid)<<held.reason;   // the previous transform and its odom still stand
  ASSERT_TRUE(role(held,"transform.sample"));EXPECT_EQ(role(held,"transform.sample")->last_seq,seq-1);
  t.core.onOdom(at,{0,0,0},observation("odom","o1",seq,time));t.core.onCloud(at,observation("cloud","c1",seq,time));
  t.core.onTick(time);
  auto b=t.status(time);
  EXPECT_TRUE(b.valid)<<b.reason;
  ASSERT_TRUE(role(b,"transform.sample")&&role(b,"robot_at_transform.sample"));
  EXPECT_EQ(role(b,"transform.sample")->last_seq,seq);
  EXPECT_EQ(role(b,"robot_at_transform.sample")->last_seq,seq);
}
TEST(TrustExecution,HeldTransformTakesTheNearestOdomNotTheFirstInWindow) {
  Trust t;const uint64_t seq=t.seq+1,time=t.time+10;const double at=seq*.1;
  t.core.onMapPose(at,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq,time,true));
  t.core.onMapOdom(at,{0,0,0},observation("transform","x1",seq,time,true));
  t.core.onOdom(at-.05,{0,0,0},observation("odom","o1",seq,time-5));   // in the window, before the stamp
  t.core.onOdom(at,{0,0,0},observation("odom","o1",seq+1,time));       // the exact match
  t.core.onCloud(at,observation("cloud","c1",seq,time));t.core.onTick(time);
  auto b=t.status(time);
  ASSERT_TRUE(role(b,"robot_at_transform.sample"));EXPECT_EQ(role(b,"robot_at_transform.sample")->last_seq,seq+1);
}
TEST(TrustExecution,HeldTransformWithoutOdomFailsClosedOnceTheWindowCloses) {
  Trust t;const uint64_t seq=t.seq+1,time=t.time+10;const double at=seq*.1;
  t.core.onMapPose(at,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq,time,true));
  t.core.onMapOdom(at,{0,0,0},observation("transform","x1",seq,time,true));
  // No odom: the next correction moves the data clock past the 0.1 s window.
  t.core.onMapPose(at+.15,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq+1,time+10,true));
  t.core.onTick(time+10);
  auto b=t.status(time+10);
  EXPECT_FALSE(b.valid);
  ASSERT_TRUE(role(b,"transform.sample"));EXPECT_EQ(role(b,"transform.sample")->last_seq,seq);
  EXPECT_FALSE(role(b,"robot_at_transform.sample"));
}
TEST(TrustExecution,RestartDropsAHeldTransform) {
  Trust t;const uint64_t seq=t.seq+1,time=t.time+10;const double at=seq*.1;
  t.core.onMapOdom(at,{0,0,0},observation("transform","x1",seq,time,true));
  auto b=observation("odom","o1",seq,time);b.generation=1;
  t.core.onOdom(at,{0,0,0},b);
  EXPECT_GT(t.core.restarts(),0);
  EXPECT_FALSE(t.status(time).valid);
  EXPECT_FALSE(role(t.status(time),"transform.sample"));
}
// P4A whole-branch review: only a transform that would be accepted may wait for its odom.
// An invalid one (e.g. incomplete_alignment), one without the current reset or a
// non-finite one is applied at once, so loc_trust stops vouching immediately, as it did
// before transforms were held; holding it kept the previous valid transform in force.
TEST(TrustExecution,InvalidTransformBeforeItsOdomInvalidatesAtOnce) {
  Trust t;ASSERT_TRUE(t.status().valid);
  const uint64_t seq=t.seq+1,time=t.time+10;const double at=seq*.1;
  t.core.onMapPose(at,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq,time,true));
  auto x=observation("transform","x1",seq,time,true);x.valid=false;x.reason="incomplete_alignment";
  t.core.onMapOdom(at,{0,0,0},x);t.core.onTick(time);
  EXPECT_FALSE(t.status(time).valid);
}
TEST(TrustExecution,TransformWithoutTheCurrentResetBeforeItsOdomInvalidatesAtOnce) {
  Trust t;ASSERT_TRUE(t.status().valid);
  const uint64_t seq=t.seq+1,time=t.time+10;const double at=seq*.1;
  t.core.onMapPose(at,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq,time,true));
  t.core.onMapOdom(at,{0,0,0},observation("transform","x1",seq,time,false));t.core.onTick(time);
  EXPECT_FALSE(t.status(time).valid);
}
TEST(TrustExecution,NonFiniteTransformBeforeItsOdomInvalidatesAtOnce) {
  Trust t;ASSERT_TRUE(t.status().valid);
  const uint64_t seq=t.seq+1,time=t.time+10;const double at=seq*.1;
  t.core.onMapPose(at,"CORRECTED",.01,.4,4.,observation("hdl","h1",seq,time,true));
  t.core.onMapOdom(at,{std::numeric_limits<double>::quiet_NaN(),0,0},observation("transform","x1",seq,time,true));t.core.onTick(time);
  EXPECT_FALSE(t.status(time).valid);
}
