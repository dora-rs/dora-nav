#include <gtest/gtest.h>
#include "execution_gate.h"
using namespace cmd_gate_dora;
using J=nlohmann::json;
namespace {
constexpr uint64_t N=1000000000ULL;
J cfg(){return {{"robot_id","r"},{"resource","base"},{"boot_id","boot"},{"lease_ns","100000000"},{"source_max_age_ns","200000000"},{"stop_window_ns","10000000"},{"stop_linear_m_s",0.01},{"stop_angular_rad_s",0.02},{"max_linear_m_s",1.0},{"max_angular_rad_s",2.0},{"localization_source","loc"},{"feedback_source","encoder"},{"max_goals",16}};}
J context(std::string id="g",std::string epoch="2"){return {{"robot_id","r"},{"resource","base"},{"task_id","t-"+id},{"backend_goal_id",id},{"backend_instance","instance"},{"boot_id","boot"},{"control_epoch",epoch},{"hard_deadline_ns","2000000000"},{"limits",{{"linear_speed_m_s",0.5},{"angular_speed_rad_s",0.8}}}};}
J renewal(J c,uint64_t seq,uint64_t until){c["sequence"]=std::to_string(seq);c["valid_until_ns"]=std::to_string(until);return c;}
J stamp(uint64_t t){return {{"value_ns",std::to_string(t)},{"clock_domain","boot"},{"uncertainty_ns","0"}};}
J feedback(uint64_t t,double speed=0){return {{"source_id","encoder"},{"source_timestamp",stamp(t)},{"valid",true},{"linear_speed_m_s",speed},{"angular_speed_rad_s",0.0},{"fault_clear",true},{"local_reset_ready",true}};}
void fresh(ExecutionGate& g,uint64_t t){g.observe_localization({{"source_id","loc"},{"source_timestamp",stamp(t)},{"valid",true},{"status",0}},t);g.observe_feedback(feedback(t),t);}
void arm(ExecutionGate& g){ASSERT_TRUE(g.bind({{"robot_id","r"},{"resource","base"},{"boot_id","boot"},{"backend_instance","instance"}}));ASSERT_TRUE(g.revoke(1,N));fresh(g,N);fresh(g,N+10000000);ASSERT_TRUE(g.rearm(1,2,N+10000000));}
}
TEST(ExecutionLease, PlannerOutputCannotExtendLease){ExecutionGate g(cfg());arm(g);auto c=context();ASSERT_TRUE(g.renew(renewal(c,1,N+100000000),N+10000000));EXPECT_DOUBLE_EQ(g.filter(N+90000000,{.4,0,.4},c).vx,.4);fresh(g,N+100000000);EXPECT_DOUBLE_EQ(g.filter(N+100000000,{.4,0,.4},c).vx,0);EXPECT_FALSE(g.state()["armed"]);EXPECT_FALSE(g.renew(renewal(c,2,N+200000000),N+100000000));}
TEST(ExecutionLease, ReplayCannotRefreshAndHardBudgetCannotGrow){ExecutionGate g(cfg());arm(g);auto c=context();ASSERT_TRUE(g.renew(renewal(c,1,N+90000000),N+10000000));EXPECT_FALSE(g.renew(renewal(c,1,N+180000000),N+80000000));auto larger=c;larger["hard_deadline_ns"]="3000000000";EXPECT_FALSE(g.renew(renewal(larger,2,N+180000000),N+80000000));EXPECT_DOUBLE_EQ(g.filter(N+90000000,{.4,0,0},c).vx,0);}
TEST(ExecutionEpoch, RetiredGoalAndOldCommandCannotUseNewLease){ExecutionGate g(cfg());arm(g);auto a=context("a"),b=context("b");ASSERT_TRUE(g.renew(renewal(a,1,N+90000000),N+10000000));ASSERT_TRUE(g.retire(a,N+20000000));ASSERT_TRUE(g.renew(renewal(b,1,N+100000000),N+20000000));EXPECT_DOUBLE_EQ(g.filter(N+30000000,{.4,0,0},a).vx,0);EXPECT_DOUBLE_EQ(g.filter(N+30000000,{.4,0,0},b).vx,.4);EXPECT_FALSE(g.renew(renewal(a,2,N+100000000),N+30000000));auto old=context("c","1");EXPECT_FALSE(g.renew(renewal(old,1,N+100000000),N+30000000));}
TEST(ExecutionLimit, TightensAndNeverLoosens){ExecutionGate g(cfg());arm(g);auto c=context();ASSERT_TRUE(g.renew(renewal(c,1,N+100000000),N+10000000));auto o=g.filter(N+20000000,{2,2,2},c);EXPECT_LE(std::hypot(o.vx,o.vy),.5);EXPECT_DOUBLE_EQ(o.wz,.8);auto smaller=c;smaller["limits"]["linear_speed_m_s"]=.2;ASSERT_TRUE(g.renew(renewal(smaller,2,N+110000000),N+20000000));EXPECT_LE(g.filter(N+30000000,{1,0,0},c).vx,.2);EXPECT_FALSE(g.renew(renewal(c,3,N+120000000),N+30000000));auto bad=smaller;bad["limits"]["acceleration"]=1;EXPECT_FALSE(g.renew(renewal(bad,3,N+120000000),N+30000000));}
TEST(ExecutionLease, SourceAgeIsNotReceiveAge){ExecutionGate g(cfg());arm(g);auto c=context();ASSERT_TRUE(g.renew(renewal(c,1,N+100000000),N+10000000));g.observe_localization({{"source_id","loc"},{"source_timestamp",stamp(1)},{"valid",true},{"status",0}},N+20000000);EXPECT_DOUBLE_EQ(g.filter(N+20000000,{.4,0,0},c).vx,0);EXPECT_FALSE(g.state()["armed"]);}
TEST(ExecutionEpoch, StartRestartAndResetNeedFreshLocalProof){ExecutionGate g(cfg());EXPECT_FALSE(g.state()["armed"]);arm(g);ASSERT_TRUE(g.revoke(2,N+20000000));EXPECT_FALSE(g.rearm(2,3,N+20000000));fresh(g,N+30000000);fresh(g,N+40000000);ASSERT_TRUE(g.rearm(2,3,N+40000000));EXPECT_FALSE(g.revoke(2,N+50000000));EXPECT_TRUE(g.state()["armed"]);EXPECT_FALSE(g.bind({{"robot_id","r"},{"resource","base"},{"boot_id","boot"},{"backend_instance","another"}}));ExecutionGate restarted(cfg());EXPECT_FALSE(restarted.state()["armed"]);}
TEST(ExecutionLease, CannotResurrectAtExpiryBeforeTimerRuns){ExecutionGate g(cfg());arm(g);auto c=context();ASSERT_TRUE(g.renew(renewal(c,1,N+90000000),N+10000000));fresh(g,N+90000000);EXPECT_FALSE(g.renew(renewal(c,2,N+180000000),N+90000000));EXPECT_FALSE(g.state()["armed"]);}
#include "gate_node_core.h"
TEST(ExecutionLease, FinalGateTimerEnforcesLeaseAndManualArmCannotBypass){
 GateNodeCore g;g.enable_execution(cfg());g.on_arm(0,true);EXPECT_FALSE(g.tick(0,N).armed);
 auto control=[&](const std::string& op,J params,uint64_t now){return g.on_execution(double(now-N)/1e9,now,{{"id","rpc"},{"op",op},{"params",params}});};
 ASSERT_TRUE(control("bind",{{"robot_id","r"},{"resource","base"},{"boot_id","boot"},{"backend_instance","instance"}},N)["ok"]);
 ASSERT_TRUE(control("revoke",{{"control_epoch","1"}},N)["ok"]);
 for(auto t:{N,N+10000000}){g.on_execution_localization({{"source_id","loc"},{"source_timestamp",stamp(t)},{"valid",true},{"status",0}},t);g.on_execution_feedback(feedback(t),t);}
 ASSERT_TRUE(control("rearm",{{"expected_epoch","1"},{"new_epoch","2"},{"reason","test"}},N+10000000)["ok"]);
 ASSERT_TRUE(control("renew",renewal(context(),1,N+100000000),N+10000000)["ok"]);
 g.on_status(.09,0);g.on_cmd(.09,.4,0,0,context());EXPECT_DOUBLE_EQ(g.tick(.09,N+90000000).cmd.vx,.4);
 g.on_status(.1,0);g.on_cmd(.1,.4,0,0,context());auto stopped=g.tick(.1,N+100000000);EXPECT_DOUBLE_EQ(stopped.cmd.vx,0);EXPECT_TRUE(stopped.cancel);EXPECT_FALSE(stopped.armed);
 g.on_arm(.11,true);EXPECT_FALSE(g.tick(.11,N+110000000).armed);
}
TEST(ExecutionLease, HardBudgetStopsDespiteValidRecentRenewals){
 ExecutionGate g(cfg());arm(g);auto c=context();uint64_t seq=1;
 for(uint64_t t=N+10000000;t<2*N;t+=50000000){fresh(g,t);ASSERT_TRUE(g.renew(renewal(c,seq++,std::min(2*N,t+100000000)),t));EXPECT_GT(g.filter(t,{.4,0,0},c).vx,0);}
 fresh(g,2*N);EXPECT_DOUBLE_EQ(g.filter(2*N,{.4,0,0},c).vx,0);EXPECT_FALSE(g.state()["armed"]);
}
TEST(ExecutionLease, RepeatedOrStaleFeedbackCannotCreateStopProof){
 ExecutionGate g(cfg());arm(g);ASSERT_TRUE(g.revoke(2,N+20000000));
 fresh(g,N+30000000);g.observe_feedback(feedback(N+30000000),N+40000000);
 EXPECT_TRUE(g.evidence(N+40000000).is_null());
 fresh(g,N+40000000);EXPECT_FALSE(g.evidence(N+40000000).is_null());
 EXPECT_TRUE(g.evidence(N+300000000).is_null());
 EXPECT_FALSE(g.rearm(2,3,N+300000000));
}

TEST(ExecutionLease, SuspendDiscontinuityLatchesBeforeNextCommand) {
  ExecutionGate g(cfg());arm(g);auto c=context();
  ASSERT_TRUE(g.observe_clocks(N+10000000,N+10000100,N+10000200));
  ASSERT_TRUE(g.renew(renewal(c,1,N+100000000),N+10000200));
  EXPECT_GT(g.filter(N+20000000,{.4,0,0},c).vx,0);
  // Monotonic remains inside the lease, but the suspend-aware clock jumps.
  EXPECT_FALSE(g.observe_clocks(N+20000000,N+1020000000,N+20000200));
  EXPECT_DOUBLE_EQ(g.filter(N+20000200,{.4,0,0},c).vx,0);
  EXPECT_FALSE(g.state()["armed"]);
  EXPECT_EQ(g.state()["reason"],"clock_discontinuity");
  EXPECT_FALSE(g.renew(renewal(c,2,N+110000000),N+20000200));
  EXPECT_FALSE(g.rearm(2,3,N+20000200));
  ASSERT_TRUE(g.observe_clocks(N+30000000,N+1030000100,N+30000200));
  fresh(g,N+40000000);fresh(g,N+50000000);
  EXPECT_TRUE(g.rearm(2,3,N+50000000));
}
