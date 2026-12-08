#include <gtest/gtest.h>
#include "execution_pose.h"
#include "source_fixtures.hpp"
using namespace dora_nav::source;
using namespace pure_pursuit;
namespace {
SourcePolicy policy(){auto p=fixture::policy();p.bindings["navcmd"]="n1";return p;}
ResetRef reset(){return {"navcmd","n1",1};}
Json pose(){auto b=fixture::leaf();b.reset_ref=reset();Json j={{"frame","map"},{"x",1.},{"y",0.},{"yaw",0.},{"pose",{{"position",{{"x",1.},{"y",0.},{"z",0.}}},{"orientation",{{"x",0.},{"y",0.},{"z",0.},{"w",1.}}}}}};attach_basis(j,b);return j;}
Json context(){return {{"robot_id","r1"},{"resource","base"},{"task_id","task"},{"backend_goal_id","goal"},{"backend_instance","nav"},{"control_epoch","1"},{"boot_id","boot"},{"hard_deadline_ns","1000"},{"limits",{{"linear_speed_m_s",.2},{"angular_speed_rad_s",.3}}}};}
RppController controller(){ControllerParams p;p.use_collision_detection=false;p.scan_timeout_s=0;RppController ctl(p);ctl.setGoal(0,"goal",1,0,std::nullopt,context());ctl.setPath(0,"goal",{{0,0},{1,0}},false,"",{},-1,context());return ctl;}
}
TEST(ExecutionPose,InvalidNearGoalCannotSucceed){ExecutionPoseCache cache(policy());cache.onExecutionReset(reset());auto j=pose();j["valid"]=false;cache.observe(j,100);auto ctl=controller();auto out=updateScoped(ctl,cache,0,100);EXPECT_EQ(out.v,0);ASSERT_FALSE(out.events.empty());EXPECT_EQ(out.events.back().state,"ABORTED");}
TEST(ExecutionPose,TimerExpiryStopsScopedUpdate){ExecutionPoseCache cache(policy());cache.onExecutionReset(reset());cache.observe(pose(),100);ASSERT_TRUE(cache.usable(199));auto ctl=controller();auto out=updateScoped(ctl,cache,0,200);EXPECT_EQ(out.v,0);EXPECT_FALSE(ctl.active());}
TEST(ExecutionPose,MalformedPacketClearsPreviousPose){ExecutionPoseCache cache(policy());cache.onExecutionReset(reset());cache.observe(pose(),100);ASSERT_TRUE(cache.usable(100));cache.observe(Json::object(),101);EXPECT_FALSE(cache.usable(101));}
TEST(ExecutionPose,FlatNestedDisagree){ExecutionPoseCache cache(policy());cache.onExecutionReset(reset());auto j=pose();j["x"]=2.;cache.observe(j,100);EXPECT_FALSE(cache.usable(100));}
TEST(ExecutionPose,ArrivalUsesDecisionSnapshot){ExecutionPoseCache cache(policy());cache.onExecutionReset(reset());cache.observe(pose(),100);auto ctl=controller();auto out=updateScoped(ctl,cache,0,101);ASSERT_FALSE(out.events.empty());auto e=out.events.back();ASSERT_EQ(e.state,"SUCCEEDED");EXPECT_EQ(e.arrival.at("basis"),pose().at("basis"));EXPECT_EQ(e.result.at("completed_at"),encode_time({101,0,"boot"}));EXPECT_EQ(e.result.at("final_pose").at("source_timestamp"),pose().at("source_timestamp"));}
