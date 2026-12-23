// Restart regressions use a deterministic solver and do not need PCL or KISS-Matcher.
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <future>
#include <limits>
#include <thread>
#include <dora_nav/odom_session.hpp>
#include "driver.h"
using namespace loc_refine_dora;
using superlio_loc_refine::RelocState;
namespace {
DriverConfig config(){DriverConfig c;c.window_s=.1;c.min_points=1;c.min_range=0;return c;}
superlio_loc_refine::RelocResult solved(){superlio_loc_refine::RelocResult r;r.accepted=true;r.reason="ok";r.x=3;return r;}
void frame(LocRefineDriver& d,double t,const std::string& session){d.onOdom(t,Eigen::Isometry3d::Identity(),{},session);d.onCloudBody(t,{Eigen::Vector3f(1,1,1)});}
}
TEST(OdomSession, StrictOptionalFieldAndLegacyCompatibility){
  using dora_nav::OdomSession;using nlohmann::json;
  EXPECT_FALSE(OdomSession::parse(json::object()));
  EXPECT_EQ(OdomSession::parse(json{{"odom_session","a"}}),std::optional<std::string>("a"));
  for(const json& bad:{json(nullptr),json(7),json(""),json(std::string(129,'a'))})EXPECT_THROW(OdomSession::parse(json{{"odom_session",bad}}),std::invalid_argument);
  OdomSession s;EXPECT_EQ(s.observe({}),OdomSession::Decision::accepted);EXPECT_TRUE(s.matches({}));
  EXPECT_EQ(s.observe("a"),OdomSession::Decision::changed);EXPECT_EQ(s.observe("a"),OdomSession::Decision::accepted);
  EXPECT_EQ(s.observe({}),OdomSession::Decision::rejected);EXPECT_FALSE(s.matches({}));EXPECT_FALSE(s.matches("b"));
  EXPECT_EQ(s.observe("b"),OdomSession::Decision::changed);EXPECT_TRUE(s.matches("b"));
}
TEST(LocRefineRestart, HundredMillisecondRestartDiscardsReadySolveAndReboots){
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  frame(d,0,"a");EXPECT_FALSE(d.tick(0));frame(d,.1,"a");EXPECT_FALSE(d.tick(.1));
  ASSERT_EQ(d.state(),RelocState::RELOCALIZING);
  frame(d,.2,"b");EXPECT_FALSE(d.tick(.2));EXPECT_EQ(d.state(),RelocState::WAIT_DATA);EXPECT_EQ(d.restarts(),1u);
  frame(d,.3,"b");EXPECT_FALSE(d.tick(.3));frame(d,.4,"b");
  const auto p=d.tick(.4);ASSERT_TRUE(p);EXPECT_EQ(p->odom_session,std::optional<std::string>("b"));
}
TEST(LocRefineRestart, AsyncOldSolveCannotPublishAfterSessionChange){
  std::promise<void> entered,release;auto gate=release.get_future().share();
  int solves = 0;  // solves are serialized by the driver
  LocRefineDriver d(config(), [&](const auto&) {
    if (++solves == 1) { entered.set_value(); gate.wait(); }
    auto r = solved();
    r.x = solves;
    return r;
  }, true);
  frame(d,0,"a");d.tick(0);frame(d,.1,"a");d.tick(.1);
  const auto ready=entered.get_future().wait_for(std::chrono::seconds(2));
  // A failed assertion still destroys the driver, whose async future waits.
  // Open the gate before returning on timeout so that failure cannot hang.
  if(ready!=std::future_status::ready)release.set_value();
  ASSERT_EQ(ready,std::future_status::ready);
  frame(d,.2,"b");release.set_value();
  EXPECT_FALSE(d.tick(.2));
  EXPECT_EQ(d.state(), RelocState::WAIT_DATA);
  EXPECT_EQ(d.restarts(), 1u);
  frame(d, .3, "b");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  std::optional<Publish> pose;
  while (!pose && std::chrono::steady_clock::now() < deadline) {
    pose = d.tick(.3);
    std::this_thread::yield();
  }
  ASSERT_TRUE(pose);
  EXPECT_EQ(pose->odom_session, std::optional<std::string>("b"));
  EXPECT_DOUBLE_EQ(pose->x, 2.);
  EXPECT_EQ(d.takeResults().size(), 1u);
}
TEST(LocRefineRestart, OldPositiveTrustCannotCompleteNewConvergence){
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  frame(d,0,"b");d.tick(0);frame(d,.1,"b");d.tick(.1);frame(d,.2,"b");ASSERT_TRUE(d.tick(.2));
  for(int i=3;i<=18;++i){double t=i*.1;frame(d,t,"b");d.onTrust(t,true,"a");d.onTrust(t,true);d.tick(t);}
  EXPECT_EQ(d.state(),RelocState::CONVERGING);
  d.onTrust(1.8,true,"b");d.tick(1.8);EXPECT_EQ(d.state(),RelocState::TRACKING);
}

namespace {
void reorderedFrame(LocRefineDriver& d,double t,const std::string& session) {
  d.onCloudBody(t,{Eigen::Vector3f(1,1,1)});
  d.onOdom(t,Eigen::Isometry3d::Identity(),{},session);
}
}
// Dora schedules distinct inputs independently, even if the producer sends odom first.
TEST(LocRefineCloudOrder, CloudBeforeOdomBootsWithoutDroppingMatchedScans) {
  int solves=0;
  LocRefineDriver d(config(),[&](const auto&){++solves;return solved();},false);
  bool published=false;
  for(int i=0;i<30;++i){double t=i*.1;reorderedFrame(d,t,"a");published|=d.tick(t).has_value();}
  EXPECT_GT(solves,0);EXPECT_TRUE(published);EXPECT_EQ(d.droppedClouds(),0u);
}
TEST(LocRefineCloudOrder, RestartRecoversWithCloudBeforeOdom) {
  int solves=0;
  LocRefineDriver d(config(),[&](const auto&){++solves;return solved();},false);
  for(int i=0;i<20;++i){double t=i*.1;frame(d,t,"a");d.tick(t);}
  const int before=solves;ASSERT_GT(before,0);
  bool published=false;
  for(int i=20;i<50;++i){double t=i*.1;reorderedFrame(d,t,"b");if(auto p=d.tick(t)){published=true;EXPECT_EQ(p->odom_session,std::optional<std::string>("b"));}}
  EXPECT_GT(solves,before);EXPECT_TRUE(published);EXPECT_EQ(d.restarts(),1u);
  EXPECT_EQ(d.droppedClouds(),1u);   // the cloud that preceded the origin change is discarded
}
TEST(LocRefineCloudOrder, PassedUnmatchedStampIsDroppedWithoutBlockingLaterClouds) {
  int solves=0;
  LocRefineDriver d(config(),[&](const auto& pts){++solves;for(const auto& p:pts)EXPECT_NE(p.x(),99.f);return solved();},false);
  d.onCloudBody(.1,{Eigen::Vector3f(99,0,0)});
  d.onCloudBody(.2,{Eigen::Vector3f(2,0,0)});
  EXPECT_EQ(d.droppedClouds(),0u);
  d.onOdom(.2,Eigen::Isometry3d::Identity(),{},"a");d.tick(.2);
  reorderedFrame(d,.3,"a");d.tick(.3);
  EXPECT_EQ(d.droppedClouds(),1u);EXPECT_GT(solves,0);
  d.onCloudBody(.1,{Eigen::Vector3f(99,0,0)});   // already older than the odom stream
  EXPECT_EQ(d.droppedClouds(),2u);
}
TEST(LocRefineCloudOrder, PendingCloudCountIsBounded) {
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  for(int i=0;i<11;++i)d.onCloudBody(i*.1,{Eigen::Vector3f(1,1,1)});
  EXPECT_EQ(d.droppedClouds(),1u);
  for(int i=1;i<11;++i)d.onOdom(i*.1,Eigen::Isometry3d::Identity(),{},"a");
  EXPECT_EQ(d.droppedClouds(),1u);   // all ten retained stamps matched
}
TEST(LocRefineCloudOrder, PendingCloudPointsAreBounded) {
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  const std::vector<Eigen::Vector3f> pts(250000,Eigen::Vector3f(1,1,1));
  for(int i=0;i<5;++i)d.onCloudBody(i*.1,pts);
  EXPECT_EQ(d.droppedClouds(),1u);   // four frames fit the million-point storage limit
  d.onCloudBody(.5,std::vector<Eigen::Vector3f>(1000001,Eigen::Vector3f(1,1,1)));
  EXPECT_EQ(d.droppedClouds(),2u);   // oversize incoming frame cannot evict the retained four
  for(int i=1;i<5;++i)d.onOdom(i*.1,Eigen::Isometry3d::Identity(),{},"a");
  EXPECT_EQ(d.droppedClouds(),2u);
}
TEST(LocRefineCloudOrder, FilteredCloudsCannotHideRetainedPointStorage) {
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  const std::vector<Eigen::Vector3f> pts(250000,Eigen::Vector3f(std::numeric_limits<float>::quiet_NaN(),0,0));
  for(int i=0;i<5;++i)d.onCloudBody(i*.1,pts);
  EXPECT_EQ(d.droppedClouds(),1u);   // the four retained vector allocations use the storage budget
  for(int i=1;i<5;++i)d.onOdom(i*.1,Eigen::Isometry3d::Identity(),{},"a");
  EXPECT_EQ(d.droppedClouds(),1u);
}
TEST(LocRefineCloudOrder, QueuedCloudUsesItsMatchingOdomAndPointFilters) {
  auto c=config();c.min_range=.5;
  std::vector<float> xs;
  LocRefineDriver d(c,[&](const auto& pts){for(const auto& p:pts){EXPECT_TRUE(p.allFinite());xs.push_back(p.x());}return solved();},false);
  const std::vector<Eigen::Vector3f> pts{{1,0,0},{.1f,0,0},{std::numeric_limits<float>::quiet_NaN(),0,0}};
  for(int i=0;i<2;++i) {
    const double t=i*.1;
    d.onCloudBody(t,pts);
    auto p=Eigen::Isometry3d::Identity();p.translation().x()=i*10.;
    d.onOdom(t,p,{},"a");d.tick(t);
  }
  ASSERT_EQ(xs.size(),2u);
  EXPECT_NE(std::find(xs.begin(),xs.end(),-9.f),xs.end());
  EXPECT_NE(std::find(xs.begin(),xs.end(),1.f),xs.end());
}
TEST(LocRefineCloudOrder, SessionChangeClearsQueuedOldClouds) {
  int solves=0;LocRefineDriver d(config(),[&](const auto&){++solves;return solved();},false);
  d.onOdom(0,Eigen::Isometry3d::Identity(),{},"a");
  d.onCloudBody(.1,{Eigen::Vector3f(1,1,1)});d.onCloudBody(.2,{Eigen::Vector3f(1,1,1)});
  EXPECT_EQ(d.droppedClouds(),0u);
  d.onOdom(.1,Eigen::Isometry3d::Identity(),{},"b");d.tick(.1);
  d.onOdom(.2,Eigen::Isometry3d::Identity(),{},"b");d.tick(.2);
  EXPECT_EQ(d.droppedClouds(),2u);EXPECT_EQ(solves,0);EXPECT_EQ(d.state(),RelocState::WAIT_DATA);
}
TEST(LocRefineCloudOrder, GenerationClockAndGapRestartsClearQueuedClouds) {
  for(int kind=0;kind<3;++kind) {
    LocRefineDriver d(config(),[](const auto&){return solved();},false);
    const double start=kind==1?10.:0.;
    d.onOdom(start,Eigen::Isometry3d::Identity(),0);
    d.onCloudBody(start+.1,{Eigen::Vector3f(1,1,1)});
    EXPECT_EQ(d.droppedClouds(),0u);
    d.onOdom(kind==1?0.:kind==2?1.:.1,Eigen::Isometry3d::Identity(),kind==0?1:0);
    EXPECT_EQ(d.restarts(),1u);EXPECT_EQ(d.droppedClouds(),1u);
  }
}
TEST(LocRefineCloudOrder, ExecutionResetClearsQueuedClouds) {
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  d.onOdom(0,Eigen::Isometry3d::Identity(),{},"a");
  d.onCloudBody(.1,{Eigen::Vector3f(1,1,1)});EXPECT_EQ(d.droppedClouds(),0u);
  d.onExecutionReset(dora_nav::source::ResetRef{"navcmd","n1",1});
  d.onOdom(.1,Eigen::Isometry3d::Identity(),{},"a");d.tick(.1);
  EXPECT_EQ(d.droppedClouds(),1u);EXPECT_EQ(d.state(),RelocState::WAIT_DATA);
}
TEST(LocRefineCloudOrder, NonfiniteCloudStampCannotPoisonFirstScanDiagnostic) {
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  for(double t:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()})d.onCloudBody(t,{Eigen::Vector3f(1,1,1)});
  for(int i=0;i<5;++i){double t=i*.1;frame(d,t,"a");d.tick(t);}
  EXPECT_EQ(d.droppedClouds(),2u);
  const auto results=d.takeResults();ASSERT_FALSE(results.empty());
  EXPECT_NO_THROW({auto j=nlohmann::json::parse(results.front());EXPECT_DOUBLE_EQ(j.at("t_first_scan").get<double>(),0.);});
}
TEST(LocRefineCloudOrder, InOrderCloudsStillBootWithoutDrops) {
  LocRefineDriver d(config(),[](const auto&){return solved();},false);
  bool published=false;
  for(int i=0;i<5;++i){double t=i*.1;frame(d,t,"a");published|=d.tick(t).has_value();}
  EXPECT_TRUE(published);EXPECT_EQ(d.droppedClouds(),0u);
}

TEST(LocRefineRestart, OnlySameTaggedSessionBridgesBriefDropout) {
  LocRefineDriver d(config(), {}, false);
  frame(d, 0, "a");
  d.onManualInitialPose(0);
  for (double t : {.6, 1.6, 2.65}) {
    frame(d, t, "a");
    EXPECT_EQ(d.restarts(), 0u);
    EXPECT_EQ(d.state(), RelocState::CONVERGING);
  }
  frame(d, 4., "a");
  EXPECT_EQ(d.restarts(), 1u);
  EXPECT_EQ(d.state(), RelocState::WAIT_DATA);
  frame(d, 3.9, "a");
  EXPECT_EQ(d.restarts(), 2u);

  for (const auto generation : {std::optional<uint64_t>{}, std::optional<uint64_t>{1}}) {
    LocRefineDriver legacy(config(), {}, false);
    legacy.onOdom(0, Eigen::Isometry3d::Identity(), generation);
    legacy.onOdom(.6, Eigen::Isometry3d::Identity(), generation);
    EXPECT_EQ(legacy.restarts(), 1u);
  }
}

TEST(LocRefineCloudOrder, RestartReclaimsOnlyCloudsBoundToNewOdom) {
  for (double old_t : {0., 3.}) {
    std::vector<float> seen;
    LocRefineDriver d(config(), [&](const auto& points) {
      for (const auto& p : points) seen.push_back(p.x());
      return solved();
    }, false);
    frame(d, old_t, "a");
    d.onCloudBody(.1, {{99,1,1}}, 123);  // stale, even though its stamp collides
    d.onCloudBody(.1, {{1,1,1}}, 456);
    d.onCloudBody(.2, {{2,1,1}}, 789);
    d.onOdom(.1, Eigen::Isometry3d::Identity(), {}, "b", 456);
    d.tick(.1);
    d.onOdom(.2, Eigen::Isometry3d::Identity(), {}, "b", 789);
    d.tick(.2);
    EXPECT_EQ(d.restarts(), 1u);
    EXPECT_EQ(d.droppedClouds(), 1u);
    std::sort(seen.begin(), seen.end());
    EXPECT_EQ(seen, (std::vector<float>{1, 2}));
  }
}

TEST(LocRefineCloudOrder, UntaggedOdomSkipsChecksumOnlyForKnownClouds) {
  LocRefineDriver d(config(), {}, false);
  const auto pose = Eigen::Isometry3d::Identity();
  d.onOdom(1., pose);
  EXPECT_FALSE(d.cloudBodyChecksum(1., "legacy"));
  EXPECT_TRUE(d.cloudBodyChecksum(1.1, "early"));
  d.onOdom(1.1, pose, {}, "b", 123);
  EXPECT_TRUE(d.cloudBodyChecksum(1.1, "tagged"));
}

TEST(LocRefineCloudOrder, ChecksumUsesAllBytesAndRejectsOldInOrderCloud) {
  LocRefineDriver d(config(), {}, false);
  EXPECT_EQ(d.cloudBodyChecksum(1., "hello"), 0xa430d84680aabd0bULL);
  d.onOdom(1., Eigen::Isometry3d::Identity(), {}, "a", 123);
  d.onCloudBody(1., {{99,1,1}}, 456);
  d.onOdom(1.1, Eigen::Isometry3d::Identity(), {}, "a", 789);
  EXPECT_EQ(d.droppedClouds(), 1u);
}

TEST(LocRefineCloudOrder, RollbackCloudSurvivesLastOldOdomBeforeNewSession) {
  LocRefineDriver d(config(), {}, false);
  const auto pose = Eigen::Isometry3d::Identity();
  d.onOdom(3., pose, {}, "a", 123);
  d.onCloudBody(3.1, {{4,1,1}}, 234);
  d.onCloudBody(.1, {{1,1,1}}, 456);
  d.onOdom(3.1, pose, {}, "a", 234);
  d.onOdom(.1, pose, {}, "b", 456);
  EXPECT_EQ(d.restarts(), 1u);
  EXPECT_EQ(d.droppedClouds(), 0u);
}

TEST(LocRefineCloudOrder, AlreadyPairedReplayStampCanBelongToRestart) {
  int solves = 0;
  LocRefineDriver d(config(), [&](const auto&) { ++solves; return solved(); }, false);
  const auto pose = Eigen::Isometry3d::Identity();
  d.onOdom(.1, pose, {}, "a", 123);
  d.onCloudBody(.1, {{1,1,1}}, 123);
  d.onCloudBody(.1, {{1,1,1}}, 123);  // first identical packet of next replay
  d.onOdom(.1, pose, {}, "b", 123);
  d.tick(.1);
  d.onCloudBody(.2, {{2,1,1}}, 456);
  d.onOdom(.2, pose, {}, "b", 456);
  d.tick(.2);
  EXPECT_EQ(solves, 1);
}

TEST(LocRefineCloudOrder, LateOldOdomPreservesNextSessionCloudInSameQueue) {
  for (double first : {.05, .1}) {
    for (bool identical : {false, true}) {
      int solves = 0;
      LocRefineDriver d(config(), [&](const auto&) { ++solves; return solved(); }, false);
      const auto pose = Eigen::Isometry3d::Identity();
      d.onOdom(0., pose, {}, "a", 111);
      d.onCloudBody(0., {{1,1,1}}, 111);
      // Each input is ordered, but both clouds arrive before the last old odom.
      d.onCloudBody(.1, {{2,1,1}}, 222);
      d.onCloudBody(first, {{identical ? 2.f : 3.f,1,1}}, identical ? 222 : 333);
      d.onOdom(.1, pose, {}, "a", 222);
      d.onOdom(first, pose, {}, "b", identical ? 222 : 333);
      d.tick(first);
      d.onCloudBody(first + .1, {{4,1,1}}, 444);
      d.onOdom(first + .1, pose, {}, "b", 444);
      d.tick(first + .1);
      EXPECT_EQ(d.droppedClouds(), 0u);
      EXPECT_EQ(solves, 1);
    }
  }
}

TEST(LocRefineCloudOrder, LostLastOldCloudDoesNotCostTheFirstNewCloud) {
  const auto pose = Eigen::Isometry3d::Identity();
  for (double first : {.05, .1}) {
    std::vector<float> seen;
    LocRefineDriver d(config(), [&](const auto& points) {
      for (const auto& p : points) seen.push_back(p.x());
      return solved();
    }, false);
    d.onOdom(0., pose, {}, "a", 111);
    d.onCloudBody(0., {{1,1,1}}, 111);
    d.onCloudBody(first, {{3,1,1}}, 333);
    d.onOdom(.1, pose, {}, "a", 222);  // Its cloud was lost during shutdown.
    d.onOdom(first, pose, {}, "b", 333);
    d.tick(first);
    d.onOdom(first + .1, pose, {}, "b", 444);
    d.onCloudBody(first + .1, {{4,1,1}}, 444);
    d.tick(first + .1);
    std::sort(seen.begin(), seen.end());
    EXPECT_EQ(seen, (std::vector<float>{3, 4}));
    EXPECT_EQ(d.droppedClouds(), 0u);
  }
}
