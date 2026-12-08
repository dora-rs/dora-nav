#include <gtest/gtest.h>
#include <future>
#include <thread>
#include "execution_basis.hpp"
#include "output_queue.hpp"
#include "source_fixtures.hpp"
using namespace dora_nav::source;
using namespace hdl_execution;
namespace {
SourceContext context(){SourceContext c;c.output={};c.output.source_id="hdl";c.output.source_instance="h1";c.output.boot_id="boot";c.output.config_revision="test";c.output.simulated=true;c.policy=fixture::policy();c.policy.bindings["lidar"]="d1";c.policy.bindings["navcmd"]="n1";c.policy.roles["scan"]={1000,40};c.tick_timeout_ns=100;return c;}
Basis scan(uint64_t seq=1,uint64_t t=100){auto c=context().output;c.source_id="lidar";c.source_instance="d1";return leaf_basis(c,seq,"scan",fixture::stamp(t),"");}
ResetRef ref(uint64_t seq=1){return {"navcmd","n1",seq};}
Json pose(){return {{"pose",{{"position",{{"x",0.},{"y",0.},{"z",0.}}},{"orientation",{{"x",0.},{"y",0.},{"z",0.},{"w",1.}}}}}};}
HdlWorkBasis work(HdlBasisState& s,uint64_t seq=1){auto w=s.capture(scan(seq));w.consumed_imu={fixture::leaf(seq)};return w;}
}
TEST(HdlExecution,QueueKeepsPerFrameBasis){HdlBasisState s(context(),true);s.beginReset(ref());auto a=work(s);auto b=s.capture(scan(2,110));auto out=s.finish(a,"CORRECTED",pose());ASSERT_TRUE(out);ASSERT_TRUE(out->valid);EXPECT_EQ(upper(*out->source_timestamp),100);}
TEST(HdlExecution,OldWorkerAfterReset){HdlBasisState s(context(),true);s.beginReset(ref());auto a=work(s);s.beginReset(ref(2));EXPECT_FALSE(s.finish(a,"CORRECTED",pose()));}
TEST(HdlExecution,MainThreadResetFencesRunningNdt){HdlBasisState s(context(),true);s.beginReset(ref());auto a=work(s);std::promise<void> started,release;auto barrier=release.get_future();auto worker=std::async(std::launch::async,[&]{started.set_value();barrier.wait();return s.finish(a,"CORRECTED",pose());});started.get_future().wait();s.beginReset(ref(2));release.set_value();EXPECT_FALSE(worker.get());}
TEST(HdlExecution,PredictedDoesNotRefreshCorrection){HdlBasisState s(context(),true);s.beginReset(ref());auto out=s.finish(work(s),"NONE",pose());ASSERT_TRUE(out);EXPECT_FALSE(out->valid);}
TEST(HdlExecution,MissingConsumedImu){HdlBasisState s(context(),true);s.beginReset(ref());auto w=s.capture(scan());auto b=s.finish(w,"CORRECTED",pose());ASSERT_TRUE(b);EXPECT_FALSE(b->valid);}
TEST(HdlExecution,ScanOffsetDoesNotRestamp){HdlBasisState s(context(),true);s.beginReset(ref());auto w=work(s);w.offset_proven=false;auto b=s.finish(w,"CORRECTED",pose());ASSERT_TRUE(b);EXPECT_FALSE(b->valid);EXPECT_EQ(encode_time(*b->source_timestamp),encode_time(*w.cloud.source_timestamp));}
TEST(HdlExecution,DroppedQueuedScanIsVisible){HdlOutputQueue q(1);OwnedResult a;a.generation=1;a.basis=fixture::leaf();q.push(a);a.basis=fixture::leaf(2);q.push(a);auto out=q.drain();ASSERT_EQ(out.size(),1);ASSERT_TRUE(out[0].basis);EXPECT_FALSE(out[0].basis->valid);EXPECT_EQ(q.dropped(),1);}
TEST(HdlExecution,SingleContextOwner) {
  struct FakeApi {
    std::thread::id owner=std::this_thread::get_id();bool in_next=false;int sends=0;
    void next_event(std::future<void> ready){EXPECT_EQ(std::this_thread::get_id(),owner);in_next=true;ready.wait();in_next=false;}
    void send_output(const OwnedResult& result){EXPECT_EQ(std::this_thread::get_id(),owner);EXPECT_FALSE(in_next);EXPECT_EQ(result.payload,"one");++sends;}
  } api;
  HdlOutputQueue q;std::promise<void> queued;
  std::thread worker([&]{OwnedResult a;a.payload="one";q.push(a);EXPECT_THROW(q.drain(),std::logic_error);queued.set_value();});
  api.next_event(queued.get_future());worker.join();for(const auto& r:q.drain())api.send_output(r);EXPECT_EQ(api.sends,1);
}
TEST(HdlExecution,TickDrainsFinalResult){HdlBasisState s(context(),true);s.beginReset(ref());auto b=s.finish(work(s),"CORRECTED",pose());ASSERT_TRUE(b);EXPECT_FALSE(s.publishable(*b,101));s.tick(101);EXPECT_TRUE(s.publishable(*b,101));EXPECT_FALSE(s.publishable(*b,201));}
TEST(HdlExecution,ShutdownNoLateContextUse){HdlOutputQueue q;OwnedResult r;r.payload="late";q.stop();std::thread worker([&]{q.push(r);});worker.join();EXPECT_TRUE(q.drain().empty());}
TEST(HdlExecution,InvalidPoseAndUnboundReset){HdlBasisState s(context(),true);EXPECT_THROW(s.beginReset({"navcmd","other",1}),std::exception);s.beginReset(ref());auto p=pose();p["pose"]["orientation"]["w"]=0.;auto out=s.finish(work(s),"CORRECTED",p);ASSERT_TRUE(out);EXPECT_FALSE(out->valid);}
TEST(HdlExecution,LatestCloudQueueRecordsDropsWithoutInventingCoverage) {
  HdlBasisState s(context(),true);s.beginReset(ref());LatestWorkQueue<HdlWorkBasis> q;
  q.push(s.capture(scan(1)));q.push(s.capture(scan(2,110)));
  EXPECT_EQ(q.dropped(),1);EXPECT_EQ(q.front().cloud.seq,2);q.pop();EXPECT_TRUE(q.empty());
}
