#include <gtest/gtest.h>
#include <fstream>
#include <deque>
#include <unistd.h>
#include "gate_fixtures.hpp"
#define main gate_node_main
#include "../../modules/safety/cmd_gate_dora/src/cmd_gate_node.cpp"
#undef main
namespace {
struct Event{std::string id,data;};std::deque<Event> input;std::vector<Event> output;Event current;
J manifest,roster;std::string mode,boot_id;uint64_t deadline;
J source_event(const std::string&kind){return {{"protocol","source.binding/v1"},{"kind",kind},{"boot_id",boot_id},{"graph_id","nav"},{"challenge_id","challenge"},{"manifest_sha256",dora_nav::source::sha256(manifest.dump())}};}
}
extern "C" void* init_dora_context_from_env(){return &input;}
extern "C" void* dora_next_event(void*){if(input.empty())return nullptr;current=input.front();input.pop_front();return &current;}
extern "C" DoraEventType read_dora_event_type(void*){return DoraEventType_Input;}
extern "C" void read_dora_input_id(void*p,char**d,size_t*n){auto&v=static_cast<Event*>(p)->id;*d=v.data();*n=v.size();}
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
  input.push_back({"execution_control",control("bind",p).dump()});input.push_back({"chassis",mode});input.push_back({"tick",""});
 }
 return 0;
}
TEST(GateIngress, ProductionMainUsesStartupBindingAndRejectsEmptyOrMalformedFeedback){
 for(const auto&bad:{"","{bad"}){
  char dir[]="/tmp/nav-gate-ingress-XXXXXX";ASSERT_NE(mkdtemp(dir),nullptr);std::string root=dir;
  auto source=J{{"source_id","gate"},{"config_revision","test"},{"frame","base"},{"simulated",true},{"tick_timeout_ns","1000000000"},{"policy",{{"bindings",{{"trust",nullptr}}},{"roles",{{"localization",{{"max_age_ns","100"},{"max_gap_ns","30"}}}}}}}};
  auto node=[&](J ids,std::string reply){return J{{"source_ids",ids},{"reply_port",reply},{"frame","base"},{"config_revision","test"},{"config_sha256",dora_nav::source::sha256(source.dump())}};};
  manifest={{"v",1},{"simulated",true},{"timeout_ns","1000000000"},{"nodes",{{"gate",node(J::array({"gate"}),"gate_reply")},{"navcmd",node(J::array({"navcmd"}),"nav_reply")},{"driver",node(J::array({"chassis","system","linear_motion","yaw_motion"}),"driver_reply")},{"trust",node(J::array({"trust"}),"trust_reply")}}},{"edges",J::array()}};
  std::ofstream(root+"/source.json")<<source.dump();std::ofstream(root+"/binding.json")<<J{{"manifest",manifest},{"node_id","gate"}}.dump();
  auto cfg=gate_config();cfg["protocol"]="nav-exec/2";cfg["backend_source"]="navcmd";cfg["driver_source"]="chassis";std::ofstream(root+"/gate.json")<<J{{"execution",cfg}}.dump();
  setenv("NAV_SOURCE_CONFIG",(root+"/source.json").c_str(),1);setenv("NAV_SOURCE_BINDING",(root+"/binding.json").c_str(),1);
  boot_id=dora_nav::source::kernel_id("/proc/sys/kernel/random/boot_id");deadline=dora_nav::source::source_now()+1000000000ULL;auto challenge=source_event("challenge");challenge["deadline_ns"]=std::to_string(deadline);
  input.clear();output.clear();mode=bad;input.push_back({"source_control",challenge.dump()});std::string path=root+"/gate.json";char name[]="gate";char*argv[]={name,path.data()};ASSERT_EQ(gate_node_main(2,argv),0);
  bool revoked=false,bound=false;for(const auto&e:output){auto j=J::parse(e.data);if(e.id=="cmd_vel"){EXPECT_EQ(j.at("v"),2);revoked|=j.at("kind")=="revoke";}if(e.id=="execution_reply")bound|=j.at("ok")==true;}
  EXPECT_TRUE(bound);EXPECT_TRUE(revoked);unsetenv("NAV_SOURCE_CONFIG");unsetenv("NAV_SOURCE_BINDING");for(auto f:{"source.json","binding.json","gate.json"})unlink((root+"/"+f).c_str());rmdir(dir);
 }
}
