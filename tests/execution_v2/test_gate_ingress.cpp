#include <gtest/gtest.h>
#include <fstream>
#include <deque>
#include <unistd.h>
#include "gate_fixtures.hpp"
#define main gate_node_main
#include "../../modules/safety/cmd_gate_dora/src/cmd_gate_node.cpp"
#undef main
namespace {
struct Event{std::string id,data;DoraEventType type=DoraEventType_Input;unsigned delay_us=0;};std::deque<Event> input;std::vector<Event> output;Event current;
J manifest,roster;std::string mode,boot_id;uint64_t deadline;
J source_event(const std::string&kind){return {{"protocol","source.binding/v1"},{"kind",kind},{"boot_id",boot_id},{"graph_id","nav"},{"challenge_id","challenge"},{"manifest_sha256",dora_nav::source::sha256(manifest.dump())}};}
}
extern "C" void* init_dora_context_from_env(){return &input;}
extern "C" void* dora_next_event(void*){if(input.empty())return nullptr;current=input.front();input.pop_front();if(current.delay_us)usleep(current.delay_us);return &current;}
extern "C" DoraEventType read_dora_event_type(void*p){return static_cast<Event*>(p)->type;}
extern "C" void read_dora_input_id(void*p,char**d,size_t*n){auto*e=static_cast<Event*>(p);if(e->type!=DoraEventType_Input){*d=nullptr;*n=0;return;}auto&v=e->id;*d=v.data();*n=v.size();}
extern "C" void read_dora_input_data(void*p,char**d,size_t*n){auto&v=static_cast<Event*>(p)->data;*d=v.data();*n=v.size();}
extern "C" void free_dora_event(void*){}
extern "C" void free_dora_context(void*){}
extern "C" int dora_send_output(void*,const char*id,size_t n,const char*data,size_t len){
 std::string port(id,n),wire(data,len);output.push_back({port,wire});if(port!="source_reply")return 0;auto r=J::parse(wire);auto kind=r.at("kind").get<std::string>();
 if(kind=="hello"){
  roster={{"gate",r.at("source_instance")},{"navcmd","nav"},{"chassis","driver"},{"system","driver"},{"linear_motion","driver"},{"yaw_motion","driver"},{"trust","trust-instance"}};auto m=source_event("install");m["roster"]=roster;m["roster_sha256"]=dora_nav::source::sha256(roster.dump());input.push_back({"source_control",m.dump()});
 }else if(kind=="installed"){auto m=source_event("activate");m["roster_sha256"]=dora_nav::source::sha256(roster.dump());input.push_back({"source_control",m.dump()});}
 else if(kind=="activated"){
  auto p=bind_params();for(auto k:{"request","ack"}){p[k]["binding"]["boot_id"]=boot_id;p[k]["binding"]["graph_id"]="nav";p[k]["binding"]["gate_instance"]=roster.at("gate");}p["request"]["valid_until_ns"]=std::to_string(deadline);
  input.push_back({"execution_control",control("bind",p).dump()});if(mode=="closed")input.push_back({"","",DoraEventType_InputClosed});else if(mode!="period")input.push_back({"chassis",mode});input.push_back({"tick",""});if(mode=="period")input.push_back({"tick","",DoraEventType_Input,30000});
 }
 return 0;
}
void run_main_fixture(const std::string&bad){
 {
  char dir[]="/tmp/nav-gate-ingress-XXXXXX";ASSERT_NE(mkdtemp(dir),nullptr);std::string root=dir;
  auto source=J{{"source_id","gate"},{"config_revision","test"},{"frame","base"},{"simulated",true},{"tick_timeout_ns","1000000000"},{"policy",{{"bindings",{{"trust",nullptr}}},{"roles",{{"localization",{{"max_age_ns","100"},{"max_gap_ns","30"}}}}}}}};
  auto node=[&](J ids,std::string reply){return J{{"source_ids",ids},{"reply_port",reply},{"frame","base"},{"config_revision","test"},{"config_sha256",dora_nav::source::sha256(source.dump())}};};
  manifest={{"v",1},{"simulated",true},{"timeout_ns","1000000000"},{"nodes",{{"gate",node(J::array({"gate"}),"gate_reply")},{"navcmd",node(J::array({"navcmd"}),"nav_reply")},{"driver",node(J::array({"chassis","system","linear_motion","yaw_motion"}),"driver_reply")},{"trust",node(J::array({"trust"}),"trust_reply")}}},{"edges",J::array()}};
  std::ofstream(root+"/source.json")<<source.dump();std::ofstream(root+"/binding.json")<<J{{"manifest",manifest},{"node_id","gate"}}.dump();
  auto cfg=gate_config();cfg["tick_timeout_ns"]="1000000000";cfg["state_period_ns"]="10000000";cfg["protocol"]="nav-exec/2";cfg["backend_source"]="navcmd";cfg["driver_source"]="chassis";std::ofstream(root+"/gate.json")<<J{{"execution",cfg}}.dump();
  setenv("NAV_SOURCE_CONFIG",(root+"/source.json").c_str(),1);setenv("NAV_SOURCE_BINDING",(root+"/binding.json").c_str(),1);
  boot_id=dora_nav::source::kernel_id("/proc/sys/kernel/random/boot_id");deadline=dora_nav::source::source_now()+1000000000ULL;auto challenge=source_event("challenge");challenge["deadline_ns"]=std::to_string(deadline);
  input.clear();output.clear();mode=bad;input.push_back({"source_control",challenge.dump()});std::string path=root+"/gate.json";char name[]="gate";char*argv[]={name,path.data()};ASSERT_EQ(gate_node_main(2,argv),0);
  bool revoked=false,bound=false;for(const auto&e:output){auto j=J::parse(e.data);if(e.id=="cmd_vel"){EXPECT_EQ(j.at("v"),2);revoked|=j.at("kind")=="revoke";}if(e.id=="execution_reply")bound|=j.at("ok")==true;}
  EXPECT_TRUE(bound);EXPECT_TRUE(revoked);if(bad=="period")EXPECT_EQ(std::count_if(output.begin(),output.end(),[](const auto&e){return e.id=="state";}),2);if(bad=="closed")for(const auto&e:output)EXPECT_NE(e.id,"state");unsetenv("NAV_SOURCE_CONFIG");unsetenv("NAV_SOURCE_BINDING");for(auto f:{"source.json","binding.json","gate.json"})unlink((root+"/"+f).c_str());rmdir(dir);
 }
}

TEST(GateIngress, ProductionMainUsesStartupBindingAndRejectsEmptyOrMalformedFeedback){for(const auto&bad:{"","{bad"})run_main_fixture(bad);}
TEST(GateIngress, ClosedInputWithdraws){run_main_fixture("closed");}
TEST(GateIngress, ConfiguredStatePeriod){run_main_fixture("period");}

namespace {
J velocity(double vx=0,double vy=0,double wz=0){return {{"linear",{{"x",vx},{"y",vy},{"z",0.}}},{"angular",{{"x",0.},{"y",0.},{"z",wz}}}};}
void raw(cmd_gate_dora::GateNodeCore&c,const char*port,const J&j,uint64_t now){c.on_execution_raw(port,j.dump(),double(now)*1e-9,now);}
void ready_core(cmd_gate_dora::GateNodeCore&c){
 c.enable_execution_v2(gate_config(),"gate");c.tick(0,0);
 raw(c,"execution_control",control("bind",bind_params()),0);
 raw(c,"execution_control",control("revoke",request()),1);
 raw(c,"execution_control",control("health",health()),2);
 for(auto t:{10,20,30})raw(c,"chassis",feedback(t/10,t),t);
 raw(c,"status",loc(30),30);c.tick(30e-9,30);c.take_execution_actions();
}
void arm_core(cmd_gate_dora::GateNodeCore&c){ready_core(c);raw(c,"execution_control",control("rearm",{{"attempt",attempt()},{"fence",fence_context()}}),40);raw(c,"chassis",arm_feedback(),41);ASSERT_EQ(c.execution_state()["armed"],true);c.take_execution_actions();}
void expect_idle(cmd_gate_dora::GateNodeCore&c,uint64_t now,bool empty){
 const auto before=c.execution_state();auto v=velocity();if(empty)v["execution"]=J::object();
 raw(c,"cmd_vel",v,now);c.tick(double(now)*1e-9,now);
 EXPECT_EQ(c.execution_state(),before);
 auto actions=c.take_execution_actions();ASSERT_FALSE(actions.driver_commands.empty());
 for(const auto&m:actions.driver_commands){EXPECT_EQ(m["kind"],"idle_zero");EXPECT_FALSE(m.contains("cmd_seq"));}
 EXPECT_TRUE(actions.cancels.empty());
}
}
TEST(GateIngress, IdleZeroAcrossRearm){
 for(bool empty:{false,true}){cmd_gate_dora::GateNodeCore c;c.enable_execution_v2(gate_config(),"gate");c.tick(0,0);
  raw(c,"execution_control",control("bind",bind_params()),0);c.take_execution_actions();expect_idle(c,0,empty);
  raw(c,"execution_control",control("revoke",request()),1);c.take_execution_actions();expect_idle(c,1,empty);
  raw(c,"execution_control",control("health",health()),2);
  for(auto t:{10,20,30})raw(c,"chassis",feedback(t/10,t),t);
  raw(c,"status",loc(30),30);c.tick(30e-9,30);c.take_execution_actions();
  raw(c,"execution_control",control("rearm",{{"attempt",attempt()},{"fence",fence_context()}}),40);c.take_execution_actions();
  ASSERT_EQ(c.execution_state()["attempt_id"],"arm");expect_idle(c,40,empty);
  raw(c,"chassis",arm_feedback(),41);c.take_execution_actions();ASSERT_EQ(c.execution_state()["armed"],true);expect_idle(c,42,empty);
 }
}
TEST(GateIngress, UnscopedNonzeroOrMalformedLatches){
 std::vector<J> bad={velocity(1e-12),velocity(-1e-12),velocity(0,1e-12),velocity(0,0,-1e-12)};
 for(auto field:{"x","y"}){auto v=velocity();v["linear"].erase(field);bad.push_back(v);}
 auto v=velocity();v["angular"].erase("z");bad.push_back(v);
 for(J value:{J(true),J("0"),J(nullptr)}){v=velocity();v["linear"]["x"]=value;bad.push_back(v);}
 for(J value:{J(nullptr),J::array(),J("context")}){v=velocity();v["execution"]=value;bad.push_back(v);}
 for(const auto&invalid:bad){SCOPED_TRACE(invalid.dump());cmd_gate_dora::GateNodeCore c;arm_core(c);raw(c,"cmd_vel",invalid,42);EXPECT_EQ(c.execution_state()["armed"],false);EXPECT_EQ(c.execution_state()["reason"],"invalid_cmd_vel");}
 cmd_gate_dora::GateNodeCore c;arm_core(c);c.on_execution_raw("cmd_vel",R"({"linear":{"x":NaN,"y":0},"angular":{"z":0}})",42e-9,42);EXPECT_FALSE(c.execution_state()["armed"].get<bool>());
}
TEST(GateIngress, IdleZeroDoesNotRenewActiveTask){
 for(bool empty:{false,true}){cmd_gate_dora::GateNodeCore c;arm_core(c);auto lease=context();lease["sequence"]="1";lease["valid_until_ns"]="60";
 raw(c,"execution_control",control("renew",lease),42);auto v=velocity(.1,0,.01);v["execution"]=context();raw(c,"cmd_vel",v,43);c.tick(43e-9,43);
 auto a=c.take_execution_actions();ASSERT_EQ(a.driver_commands.back()["cmd_seq"],"1");
 expect_idle(c,50,empty);
 // A scoped zero still uses the active context and increments its command sequence.
 v=velocity();v["execution"]=context();raw(c,"cmd_vel",v,51);c.tick(51e-9,51);a=c.take_execution_actions();EXPECT_EQ(a.driver_commands.back()["kind"],"motion");EXPECT_EQ(a.driver_commands.back()["cmd_seq"],"2");
 expect_idle(c,59,empty);c.tick(60e-9,60);EXPECT_FALSE(c.execution_state()["armed"].get<bool>());EXPECT_EQ(c.execution_state()["reason"],"lease_expired");
 }
}
TEST(GateIngress, CurveLimitUsesOriginalTwist){
 struct Case{double vx,wz,linear,angular,want_vx,want_wz;};
 for(const auto&v:std::vector<Case>{{.3,.14,.15,.4,.15,.07},{-.2,-.09,.1,.4,-.1,-.045},{.3,.14,.3,.035,.075,.035},{0,.1,.3,.05,0,.05},{0,0,.3,.4,0,0}}){
  cmd_gate_dora::GateParams p;p.max_vx=.15;p.min_vx=-.1;p.max_wz=.08;
  cmd_gate_dora::GateNodeCore c(p);arm_core(c);auto ctx=context();ctx["limits"]["linear_speed_m_s"]=v.linear;ctx["limits"]["angular_speed_rad_s"]=v.angular;
  auto lease=ctx;lease["sequence"]="1";lease["valid_until_ns"]="60";raw(c,"execution_control",control("renew",lease),42);
  auto cmd=velocity(v.vx,0,v.wz);cmd["execution"]=ctx;raw(c,"cmd_vel",cmd,43);c.tick(43e-9,43);auto a=c.take_execution_actions();ASSERT_FALSE(a.driver_commands.empty());
  const auto&m=a.driver_commands.back();ASSERT_EQ(m["kind"],"motion");EXPECT_NEAR(m["vx"].get<double>(),v.want_vx,1e-12);EXPECT_NEAR(m["wz"].get<double>(),v.want_wz,1e-12);
 }
}
TEST(GateIngress, ScopedLateralVelocityCannotBeHiddenByLegacyClamp){
 cmd_gate_dora::GateNodeCore c;arm_core(c);auto lease=context();lease["sequence"]="1";lease["valid_until_ns"]="60";raw(c,"execution_control",control("renew",lease),42);
 auto cmd=velocity(.1,.01,.01);cmd["execution"]=context();raw(c,"cmd_vel",cmd,43);c.tick(43e-9,43);EXPECT_FALSE(c.execution_state()["armed"].get<bool>());
}
