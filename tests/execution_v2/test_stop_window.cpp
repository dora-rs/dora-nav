#include <gtest/gtest.h>
#include <algorithm>
#include <iostream>
#include <map>
#include <vector>
#include "fixtures.hpp"
#include "stop_window.h"
using cmd_gate_dora::StopWindow;
TEST(Window, AllStartsAfterFence){StopWindow w(window_policy(),binding());w.fence(ack());w.observe(feedback(1,5),15);w.observe(feedback(2,20),20);EXPECT_FALSE(w.evidence(fence_context(),20));w.observe(feedback(3,30),30);auto e=w.evidence(fence_context(),30);ASSERT_TRUE(e);EXPECT_EQ((*e)["evidence"]["sampled_at"],stamp(20));}
TEST(Window, SlowSystemFastMotion){StopWindow w(window_policy(),binding());w.fence(ack());auto a=feedback(1,20);w.observe(a,20);auto b=feedback(2,25);b["sources"]["system"]=a["sources"]["system"];w.observe(b,25);auto c=feedback(3,30);c["sources"]["system"]=a["sources"]["system"];w.observe(c,30);EXPECT_FALSE(w.evidence(fence_context(),30));auto d=feedback(4,40);d["sources"]["system"]["seq"]="2";w.observe(d,40);EXPECT_TRUE(w.evidence(fence_context(),40));}
TEST(Window, MissingSampleBreaksContinuity){StopWindow w(window_policy(),binding());w.fence(ack());w.observe(feedback(1,20),20);w.observe(feedback(3,30),30);EXPECT_FALSE(w.evidence(fence_context(),30));w.observe(feedback(4,40),40);EXPECT_TRUE(w.evidence(fence_context(),40));}
TEST(Window, FaultDoesNotEraseTrustedMeasurement){StopWindow w(window_policy(),binding());w.fence(ack());for(int i=1;i<=2;++i){auto f=feedback(i,10+i*10);f["fault_clear"]=false;f["local_reset_ready"]=false;w.observe(f,10+i*10);}EXPECT_TRUE(w.evidence(fence_context(),30));}
TEST(Window, RetryKeepsBarrier){StopWindow w(window_policy(),binding());w.fence(ack());w.observe(feedback(1,20),20);w.observe(feedback(2,30),30);w.fence(ack());EXPECT_TRUE(w.evidence(fence_context(),30));EXPECT_FALSE(w.evidence(fence_context(25),30));w.observe(feedback(3,40),40);EXPECT_TRUE(w.evidence(fence_context(25),40));}
TEST(Window, IntermediateMotionAndErrorsBreakWindow){auto p=window_policy();p["sources"]["linear_motion"]["error_bound"]=.002;StopWindow w(p,binding());w.fence(ack());w.observe(feedback(1,20),20);auto m=feedback(2,25);m["sources"]["linear_motion"]["values"]["linear_m_s"]=.02;m["linear_speed_m_s"]=.02;w.observe(m,25);w.observe(feedback(3,30),30);EXPECT_FALSE(w.evidence(fence_context(),30));w.observe(feedback(4,40),40);auto e=w.evidence(fence_context(),40);ASSERT_TRUE(e);EXPECT_DOUBLE_EQ((*e)["evidence"]["linear_speed_m_s"],.002);}
TEST(Window, WrongModeInstanceFutureAndConflictingSequence){for(int mode=0;mode<4;++mode){StopWindow w(window_policy(),binding());w.fence(ack());w.observe(feedback(1,20),20);auto f=feedback(2,30);if(mode==0)f["simulated"]=false;if(mode==1)f["sources"]["system"]["source_instance"]="other";if(mode==2)f["sources"]["system"]["source_timestamp"]=stamp(40);if(mode==3){f=feedback(1,20);f["sources"]["linear_motion"]["values"]["linear_m_s"]=1.;}EXPECT_THROW(w.observe(f,30),std::exception);EXPECT_FALSE(w.evidence(fence_context(),30));}}
TEST(Window, BoundedHistoryAndDuplicateDoNotInventDuration){auto p=window_policy();p["history_capacity"]=2;StopWindow w(p,binding());w.fence(ack());for(int i=1;i<5;++i)w.observe(feedback(i,20+i),20+i);EXPECT_FALSE(w.evidence(fence_context(),24));w.observe(feedback(4,24),30);EXPECT_FALSE(w.evidence(fence_context(),30));}
TEST(Window, ChangedErrorOnRepeatedObservationInvalidatesOldProof){StopWindow w(window_policy(),binding());w.fence(ack());w.observe(feedback(1,20),20);auto end=feedback(2,30);w.observe(end,30);ASSERT_TRUE(w.evidence(fence_context(),30));end["sample_seq"]="3";end["measurement_error"]["linear_m_s"]=1.;w.observe(end,31);EXPECT_FALSE(w.evidence(fence_context(),31));}
TEST(Window, OutputConformsToStrictPrivateSchema){StopWindow w(window_policy(),binding());w.fence(ack());w.observe(feedback(1,20),20);w.observe(feedback(2,30),30);auto e=w.evidence(fence_context(),30);ASSERT_TRUE(e);EXPECT_NO_THROW(dora_nav::execution_v2::encode_message("StopEnvelope",*e));}

// O8 (Tracer Mini, EPYC #117 follow-up (b)): a driver whose roles arrive at 5 Hz (system), 50 Hz (linear_motion) and
// 200 Hz (yaw_motion), publishing one feedback snapshot per role sample (Hunter's collector does the same: each
// sample changes the snapshot), the robot standing still. With window_ns, stop_linear and stop_angular stated and the
// system max_gap over its 200 ms period, the gate holds stop evidence within 500 ms of the stop barrier, whatever the
// system sample's phase. With P4A's 150 ms system max_gap every system sample breaks the window: no evidence at all.
namespace {
constexpr uint64_t kMs=1000000;
struct Role{const char*name;uint64_t period_ns;uint64_t seq=0;uint64_t last_ns=0;};
J o8_policy(uint64_t system_max_gap_ns){
 J p=window_policy();p["window_ns"]=std::to_string(200*kMs);p["history_capacity"]=512;p["stop_linear"]=.01;p["stop_angular"]=.01;
 p["sources"]["system"].update({{"max_age_ns",std::to_string(500*kMs)},{"max_gap_ns",std::to_string(system_max_gap_ns)}});
 p["sources"]["linear_motion"].update({{"max_age_ns",std::to_string(300*kMs)},{"max_gap_ns",std::to_string(100*kMs)}});
 p["sources"]["yaw_motion"].update({{"max_age_ns",std::to_string(300*kMs)},{"max_gap_ns",std::to_string(80*kMs)}});
 return p;
}
// First time after the barrier that the window gives evidence (0: none by barrier + 2 s). The barrier is the fence
// context's receipt at barrier_ns (after fixtures' ack at 10 ns); the gate applies the fence at the barrier.
uint64_t first_evidence_ns(const J&policy,uint64_t system_phase_ns,uint64_t barrier_ns){
 StopWindow w(policy,binding());
 std::vector<Role> roles{{"system",200*kMs},{"linear_motion",20*kMs},{"yaw_motion",5*kMs}};
 std::map<uint64_t,std::vector<size_t>> events;      // time -> roles sampled then, in role order
 const uint64_t end=barrier_ns+2000*kMs;
 for(size_t i=0;i<roles.size();++i)
  for(uint64_t t=(i==0?system_phase_ns:roles[i].period_ns/2)+kMs;t<=end;t+=roles[i].period_ns)events[t].push_back(i);
 uint64_t sample=0;bool fenced=false;
 for(const auto&[t,sampled]:events){
  if(!fenced&&t>barrier_ns){w.fence(ack());fenced=true;}
  for(size_t i:sampled){
   auto&r=roles[i];r.seq++;r.last_ns=t;
   if(roles[0].seq==0||roles[1].seq==0||roles[2].seq==0)continue;     // the driver publishes once every role is known
   J f=feedback(++sample,t);
   for(const auto&x:roles){auto&s=f["sources"][x.name];s["seq"]=std::to_string(x.seq);s["source_timestamp"]=stamp(x.last_ns);}
   w.observe(f,t);
   if(fenced&&w.evidence(fence_context(barrier_ns),t))return t;
  }
 }
 return 0;
}
}
TEST(Window, O8StopEvidenceWithin500msAt5And50And200Hz){
 const uint64_t barrier=300*kMs;uint64_t worst=0;
 std::vector<uint64_t> phases;for(uint64_t phase=0;phase<200*kMs;phase+=5*kMs)phases.push_back(phase);
 phases.push_back(199*kMs);       // the system sample just before the barrier's phase: the latest first sample after it
 for(uint64_t phase:phases){
  const auto at=first_evidence_ns(o8_policy(300*kMs),phase,barrier);
  ASSERT_GT(at,0u)<<"no stop evidence, system phase "<<phase/kMs<<" ms";
  EXPECT_GE(at-barrier,200*kMs)<<"evidence before window_ns, system phase "<<phase/kMs<<" ms";
  EXPECT_LE(at-barrier,500*kMs)<<"system phase "<<phase/kMs<<" ms";
  worst=std::max(worst,at-barrier);
 }
 RecordProperty("worst_stop_evidence_ms",std::to_string(worst/kMs));
 std::cout<<"O8 worst stop evidence after the barrier: "<<worst/kMs<<" ms\n";
}
TEST(Window, O8SystemMaxGapUnderItsPeriodNeverGivesEvidence){
 for(uint64_t phase:std::vector<uint64_t>{0,50*kMs,199*kMs})EXPECT_EQ(first_evidence_ns(o8_policy(150*kMs),phase,300*kMs),0u)<<"system phase "<<phase/kMs<<" ms";
}
