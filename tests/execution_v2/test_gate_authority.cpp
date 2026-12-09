#include <gtest/gtest.h>
#include "fixtures.hpp"
#include "execution_v2.h"
using cmd_gate_dora::ExecutionGateV2;
#include "gate_fixtures.hpp"
TEST(Gate, PendingNeverArmed){ExecutionGateV2 g(gate_config(),"gate");bound(g);auto a=g.on_control(control("rearm",{{"attempt",attempt()},{"fence",fence_context()}}),40);ASSERT_FALSE(a.relay_replies.empty());EXPECT_EQ(a.relay_replies[0]["phase"],"prepare");EXPECT_EQ(g.state()["armed"],false);g.on_feedback(arm_feedback(),41);EXPECT_EQ(g.state()["armed"],true);EXPECT_EQ(g.state()["reason"],"awaiting_lease");}
TEST(Gate, LateAckCannotRevive){ExecutionGateV2 g(gate_config(),"gate");bound(g);g.on_control(control("rearm",{{"attempt",attempt()},{"fence",fence_context()}}),40);g.on_control(control("revoke",request("new-stop",2)),41);g.on_feedback(arm_feedback(),42);EXPECT_EQ(g.state()["armed"],false);}
TEST(Gate, InvalidIdleFeedbackLatches){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);auto old=feedback(1,10);old["valid"]=false;auto a=g.on_feedback(old,42);EXPECT_EQ(g.state()["armed"],false);ASSERT_FALSE(a.driver_commands.empty());EXPECT_EQ(a.driver_commands.back()["kind"],"revoke");auto seq=g.state()["fence_seq"];g.on_feedback(old,43);EXPECT_EQ(g.state()["fence_seq"],seq);}
TEST(Gate, HealthCannotRenewTask){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);auto lease=context();lease["sequence"]="1";lease["valid_until_ns"]="60";g.on_control(control("renew",lease),42);auto motion=g.filter({.1,0.,.01},context(),43);ASSERT_FALSE(motion.driver_commands.empty());EXPECT_EQ(motion.driver_commands.back()["kind"],"motion");g.on_control(control("health",health(2,50,250)),50);g.tick(60);EXPECT_EQ(g.state()["armed"],false);}
TEST(Gate, StopUnbound){ExecutionGateV2 g(gate_config(),"gate");auto a=g.on_control(control("stop_unbound",J::object()),0);ASSERT_EQ(a.driver_commands.size(),1u);EXPECT_EQ(a.driver_commands[0]["kind"],"stop_unbound");EXPECT_EQ(g.state()["armed"],false);}
TEST(Gate, FenceAckAndRetryAreDriverConfirmed){ExecutionGateV2 g(gate_config(),"gate");g.on_control(control("bind",bind_params()),0);auto a=g.on_control(control("revoke",request()),1);EXPECT_EQ(a.relay_replies[0]["phase"],"pending");g.on_feedback(feedback(1,10),10);auto b=g.on_control(control("revoke",request()),11);ASSERT_EQ(b.relay_replies[0]["value"],ack());auto c=g.on_control(control("revoke",request()),12);EXPECT_EQ(c.relay_replies[0]["value"],ack());}
TEST(Gate, TickAndClockFailureInvalidateIdleAuthority){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);g.tick(75);EXPECT_EQ(g.state()["armed"],false);ExecutionGateV2 h(gate_config(),"gate");arm_gate(h);h.tick(1);EXPECT_EQ(h.state()["armed"],false);}
TEST(Gate, BindRequiresMatchingNonceAndDeadline){for(int k=0;k<2;++k){ExecutionGateV2 g(gate_config(),"gate");auto p=bind_params();if(k==0)p["ack"]["bind_nonce"]="other";auto result=g.on_control(control("bind",p),k==1?50:0);EXPECT_EQ(g.state()["bound"],false);EXPECT_EQ(result.relay_replies[0]["ok"],false);}}
TEST(Gate, MissingTicksDoNotRetainAuthorityUnderInputTraffic){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);g.on_control(control("health",health(2,62,200)),62);EXPECT_EQ(g.state()["armed"],false);}
#include "gate_node_core.h"
TEST(Gate, CoreRoutesV2WithoutLegacyGraceOrOptimisticArm){cmd_gate_dora::GateNodeCore c;c.enable_execution_v2(gate_config(),"gate");c.on_arm(0,true,0);EXPECT_EQ(c.execution_state()["armed"],false);c.on_execution(0,0,control("bind",bind_params()));c.on_execution(0,1,control("revoke",request()));auto actions=c.take_execution_actions();ASSERT_FALSE(actions.driver_commands.empty());EXPECT_EQ(actions.driver_commands.back()["kind"],"revoke");c.on_execution_feedback(feedback(1,10),10);actions=c.take_execution_actions();ASSERT_FALSE(actions.relay_replies.empty());EXPECT_EQ(actions.relay_replies.back()["phase"],"final");}
TEST(Gate, MalformedIngressAlwaysRevokes){for(const auto&port:{"chassis","status","cmd_vel","execution_control"})for(const auto&raw:{"","{bad","{\"valid\":true,\"valid\":false}"}){cmd_gate_dora::GateNodeCore c;c.enable_execution_v2(gate_config(),"gate");c.on_execution(0,0,control("bind",bind_params()));c.take_execution_actions();c.on_execution_raw(port,raw,0,1);auto a=c.take_execution_actions();ASSERT_FALSE(a.driver_commands.empty());EXPECT_EQ(a.driver_commands.back()["kind"],"revoke");}}
TEST(Gate, PendingRetirementToleratesPreFenceDriverFeedback){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);J retire={{"binding",binding()},{"simulated",true},{"kind","retire"},{"operation_id","retire"},{"control_epoch","2"},{"task_id","task"},{"backend_goal_id","goal"}};g.on_control(control("retire",retire),42);auto old=arm_feedback();old["sample_seq"]="5";g.on_feedback(old,43);EXPECT_EQ(g.state()["armed"],true);EXPECT_EQ(g.state()["fence_seq"],"2");}
TEST(Gate, NewTargetCannotStartBeforePostRetireWindow){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);J retire={{"binding",binding()},{"simulated",true},{"kind","retire"},{"operation_id","retire"},{"control_epoch","2"},{"task_id","task"},{"backend_goal_id","goal"}};g.on_control(control("retire",retire),42);auto f=arm_feedback();f["sample_seq"]="5";f["authorization"]["applied_fence_seq"]="2";f["authorization"]["last_fence"]={{"request",retire},{"fence_seq","2"},{"applied_fence_seq","2"}};g.on_feedback(f,43);auto lease=context();lease["backend_goal_id"]="next";lease["task_id"]="next-task";lease["sequence"]="1";lease["valid_until_ns"]="60";auto a=g.on_control(control("renew",lease),44);ASSERT_FALSE(a.relay_replies.empty());EXPECT_EQ(a.relay_replies.back()["ok"],false);}
TEST(Gate, DriverAckEpochMustMatchFence){ExecutionGateV2 g(gate_config(),"gate");g.on_control(control("bind",bind_params()),0);g.on_control(control("revoke",request()),1);auto f=feedback(1,10);f["authorization"]["control_epoch"]="2";auto a=g.on_feedback(f,10);for(const auto&r:a.relay_replies)EXPECT_NE(r["phase"],"final");auto retry=g.on_control(control("revoke",request()),11);EXPECT_EQ(retry.relay_replies[0]["phase"],"pending");}
TEST(Gate, StopRevisionCannotRegress){ExecutionGateV2 g(gate_config(),"gate");g.on_control(control("bind",bind_params()),0);auto first=request();first["stop_revision"]="2";g.on_control(control("revoke",first),1);auto older=request("older");older["stop_revision"]="1";auto a=g.on_control(control("revoke",older),2);EXPECT_EQ(a.relay_replies.back()["ok"],false);EXPECT_EQ(g.state()["fence_seq"],"1");}
TEST(Gate, LocalConfirmationReadinessIsOnlyRearmEligibility){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);auto f=feedback(5,42);f["armed"]=true;f["authorization"]["state"]="armed";f["authorization"]["control_epoch"]="2";f["authorization"]["attempt_id"]="arm";f["local_reset_ready"]=false;g.on_feedback(f,42);EXPECT_EQ(g.state()["armed"],true);}
TEST(Gate, ScopedCancelRetiresTargetWithoutRevokingEpoch){ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);auto lease=context();lease["sequence"]="1";lease["valid_until_ns"]="60";g.on_control(control("renew",lease),42);auto a=g.cancel_target({{"goal_id","goal"},{"execution",context()}},43);ASSERT_FALSE(a.driver_commands.empty());EXPECT_EQ(a.driver_commands.back()["kind"],"retire");EXPECT_EQ(g.state()["armed"],true);EXPECT_EQ(g.state()["control_epoch"],"2");ASSERT_FALSE(a.cancels.empty());EXPECT_EQ(a.cancels.back()["goal_id"],"goal");auto replay=g.cancel_target({{"goal_id","goal"},{"execution",context()}},44);EXPECT_TRUE(replay.driver_commands.empty());}
TEST(Gate, MaximumInstanceStillProducesValidNegativeCommand){auto cfg=gate_config();std::string instance(128,'g');cfg["binding"]["gate_instance"]=instance;ExecutionGateV2 g(cfg,instance);auto a=g.on_control(control("stop_unbound",J::object()),0);ASSERT_EQ(a.driver_commands.size(),1u);EXPECT_NO_THROW(dora_nav::execution_v2::encode_message("DriverCommand",a.driver_commands[0]));}
TEST(Gate, EvidenceReportsNewerLocalFenceWhileAckPending){ExecutionGateV2 g(gate_config(),"gate");bound(g);g.on_control(control("revoke",request("new-stop")),31);auto a=g.on_control(control("evidence",fence_context()),32);ASSERT_FALSE(a.relay_replies.empty());auto r=a.relay_replies.back();EXPECT_EQ(r["ok"],false);EXPECT_EQ(r["error"],"FENCE_SUPERSEDED");ASSERT_TRUE(r["value"].is_object());EXPECT_EQ(r["value"]["current_operation_id"],"new-stop");EXPECT_EQ(r["value"]["ack_pending"],true);}
TEST(Gate, NegativeLocalizationCannotBeUndoneByFreshReplay){
 for(int variant=0;variant<3;++variant){ExecutionGateV2 g(gate_config(),"gate");bound(g);auto bad=loc(31);
  if(variant==0){bad["basis"]["valid"]=false;bad["valid"]=false;}
  else if(variant==1)bad["status"]=1;
  else {bad["basis"]["source_instance"]="restarted";bad["valid"]=false;}
  g.on_localization(bad,31);g.on_localization(loc(30),32);
  auto a=g.on_control(control("rearm",{{"attempt",attempt()},{"fence",fence_context()}}),40);
  ASSERT_FALSE(a.relay_replies.empty());EXPECT_FALSE(a.relay_replies.back()["ok"].get<bool>());
 }
}
TEST(Gate, PendingFenceRetryResendsIdenticalDriverCommand){
 ExecutionGateV2 g(gate_config(),"gate");g.tick(0);g.on_control(control("bind",bind_params()),0);
 auto first=g.on_control(control("revoke",request(),"first-rpc"),1);ASSERT_EQ(first.driver_commands.size(),1u);
 auto retry=g.on_control(control("revoke",request(),"retry-rpc"),2);
 ASSERT_EQ(retry.driver_commands.size(),1u);EXPECT_EQ(retry.driver_commands[0],first.driver_commands[0]);
 g.on_feedback(feedback(1,10),10);auto done=g.on_control(control("revoke",request(),"done-rpc"),11);
 EXPECT_TRUE(done.driver_commands.empty());EXPECT_EQ(done.relay_replies.back()["value"],ack());
}
TEST(Gate, ForeignRetirementDoesNotCancelActiveTarget){
 ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);auto c=context();c["sequence"]="1";c["valid_until_ns"]="60";g.on_control(control("renew",c),42);
 J wrong={{"binding",binding()},{"simulated",true},{"kind","retire"},{"operation_id","old-target-new-operation"},{"control_epoch","2"},{"task_id","old-task"},{"backend_goal_id","old-goal"}};
 auto a=g.on_control(control("retire",wrong),43);EXPECT_TRUE(a.cancels.empty());EXPECT_TRUE(a.driver_commands.empty());EXPECT_EQ(g.state()["reason"],"lease");EXPECT_TRUE(g.state()["armed"]);
}
// Orin P4A shakedown old_task_after_successor (user decision 2026-12-04): a /2 cancel retires
// through the coordinator first; the later legacy cancel_request for that retired goal must
// only clean up the planner. A gate-owned fence here superseded the coordinator's retire
// (STALE_TARGET, then FENCE_SUPERSEDED) and latched the resource.
TEST(Gate, CancelOfAGoalTheCoordinatorRetiredOnlyCleansUpThePlanner){
 ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);auto lease=context();lease["sequence"]="1";lease["valid_until_ns"]="60";g.on_control(control("renew",lease),42);
 J retire={{"binding",binding()},{"simulated",true},{"kind","retire"},{"operation_id","retire"},{"control_epoch","2"},{"task_id","task"},{"backend_goal_id","goal"}};
 auto retired=g.on_control(control("retire",retire),43);ASSERT_EQ(retired.cancels.size(),1u);EXPECT_EQ(retired.cancels[0]["reason"],"execution_fence");
 const auto fence=g.state()["fence_seq"];
 auto a=g.cancel_target({{"goal_id","goal"},{"execution",context()}},44);
 EXPECT_TRUE(a.driver_commands.empty());ASSERT_EQ(a.cancels.size(),1u);
 EXPECT_EQ(a.cancels[0]["goal_id"],"goal");EXPECT_EQ(a.cancels[0]["reason"],"user");EXPECT_EQ(a.cancels[0]["execution"],context());
 EXPECT_EQ(g.state()["fence_seq"],fence);EXPECT_EQ(g.state()["armed"],true);EXPECT_EQ(g.state()["control_epoch"],"2");
 auto resend=g.on_control(control("retire",retire,"rpc2"),45);ASSERT_EQ(resend.relay_replies.size(),1u);
 EXPECT_EQ(resend.relay_replies[0]["ok"],true);EXPECT_EQ(resend.relay_replies[0]["phase"],"pending");
 auto other=context();other["control_epoch"]="1";
 auto stale=g.cancel_target({{"goal_id","goal"},{"execution",other}},46);EXPECT_TRUE(stale.cancels.empty());EXPECT_TRUE(stale.driver_commands.empty());EXPECT_EQ(g.state()["armed"],true);
}
// P4B shakedown 9 relocalization_reset: a retire was pending at the gate when a concurrent revoke replaced it; its
// waiter was never answered, the gateway RPC timed out and the coordinator's health hold for it never cleared.
static const J*reply_to(const cmd_gate_dora::GateActions&a,const std::string&id){for(const auto&r:a.relay_replies)if(r["id"]==id)return &r;return nullptr;}
TEST(Gate, NewerFenceAnswersWaitersOfThePendingFenceItReplaces){
 {ExecutionGateV2 g(gate_config(),"gate");arm_gate(g);J retire={{"binding",binding()},{"simulated",true},{"kind","retire"},{"operation_id","retire"},{"control_epoch","2"},{"task_id","task"},{"backend_goal_id","goal"}};
  auto p=g.on_control(control("retire",retire,"retire-rpc"),42);ASSERT_NE(reply_to(p,"retire-rpc"),nullptr);EXPECT_EQ((*reply_to(p,"retire-rpc"))["phase"],"pending");
  auto a=g.on_control(control("revoke",request("new-stop",2),"revoke-rpc"),43);const J*old=reply_to(a,"retire-rpc");ASSERT_NE(old,nullptr);
  EXPECT_EQ((*old)["ok"],false);EXPECT_EQ((*old)["phase"],"final");EXPECT_EQ((*old)["error"],"FENCE_SUPERSEDED");
  EXPECT_EQ((*old)["value"]["requested_operation_id"],"retire");EXPECT_EQ((*old)["value"]["current_operation_id"],"new-stop");
  EXPECT_EQ((*old)["value"]["current_fence_seq"],g.state()["fence_seq"]);EXPECT_EQ((*old)["value"]["ack_pending"],true);
  EXPECT_NO_THROW(dora_nav::execution_v2::encode_message("FenceSuperseded",(*old)["value"]));
  ASSERT_NE(reply_to(a,"revoke-rpc"),nullptr);EXPECT_EQ((*reply_to(a,"revoke-rpc"))["phase"],"pending");}
 {ExecutionGateV2 g(gate_config(),"gate");bound(g);g.on_control(control("revoke",request("a"),"a-rpc"),31);auto a=g.on_control(control("revoke",request("b"),"b-rpc"),32);
  const J*old=reply_to(a,"a-rpc");ASSERT_NE(old,nullptr);EXPECT_EQ((*old)["error"],"FENCE_SUPERSEDED");EXPECT_EQ((*old)["value"]["current_operation_id"],"b");
  auto ack=feedback(4,33);ack["authorization"]["applied_fence_seq"]=g.state()["fence_seq"];ack["authorization"]["last_fence"]={{"request",request("b")},{"fence_seq",g.state()["fence_seq"]},{"applied_fence_seq",g.state()["fence_seq"]}};
  auto done=g.on_feedback(ack,33);ASSERT_EQ(done.relay_replies.size(),1u);EXPECT_EQ(done.relay_replies[0]["id"],"b-rpc");EXPECT_EQ(done.relay_replies[0]["phase"],"final");}
}
TEST(Gate, ZeroReverseLimitStopsAReverseCommand){
 // A differential base that never reverses (profile max_reverse 0): a reverse command, turning or not, becomes a stop.
 auto cfg=gate_config();cfg["max_reverse"]=0.;ExecutionGateV2 g(cfg,"gate");arm_gate(g);
 auto lease=context();lease["sequence"]="1";lease["valid_until_ns"]="60";g.on_control(control("renew",lease),42);
 auto motion=g.filter({-.1,0.,.1},context(),43);ASSERT_FALSE(motion.driver_commands.empty());
 const auto m=motion.driver_commands.back();EXPECT_EQ(m["kind"],"motion");
 EXPECT_EQ(m["vx"].get<double>(),0.);EXPECT_EQ(m["wz"].get<double>(),0.);
 auto forward=g.filter({.1,0.,.1},context(),44);EXPECT_GT(forward.driver_commands.back()["vx"].get<double>(),0.);
}
