#include <gtest/gtest.h>
#include <fstream>
#include <unistd.h>
#define main controller_node_main
#include "../../modules/planner/local_planner/pure_pursuit_dora/src/pure_pursuit_dora_node.cpp"
#undef main
namespace {
using Event=std::pair<std::string,std::string>;
std::vector<Event> events,outputs;size_t cursor=0;
}
extern "C" void* init_dora_context_from_env(){return &cursor;}
extern "C" void* dora_next_event(void*){return cursor<events.size()?&events[cursor++]:nullptr;}
extern "C" DoraEventType read_dora_event_type(void*){return DoraEventType_Input;}
extern "C" void read_dora_input_id(void* p,char** s,size_t* n){auto& v=static_cast<Event*>(p)->first;*s=v.data();*n=v.size();}
extern "C" void read_dora_input_data(void* p,char** s,size_t* n){auto& v=static_cast<Event*>(p)->second;*s=v.data();*n=v.size();}
extern "C" int dora_send_output(void*,const char* p,size_t n,const char* d,size_t l){outputs.emplace_back(std::string(p,n),std::string(d,l));return 0;}
extern "C" void free_dora_event(void*){}
extern "C" void free_dora_context(void*){}
TEST(ControllerIngress,EmptySourceInputsCannotSucceedAtOldPose) {
  using namespace dora_nav::source;
  for(const std::string bad_port:{"pose","initialpose"}) {
    char dir[]="/tmp/nav-controller-test-XXXXXX";ASSERT_NE(mkdtemp(dir),nullptr);
    const auto cfg=std::string(dir)+"/source.json";const auto boot=kernel_id("/proc/sys/kernel/random/boot_id");const auto t=clock_ns(CLOCK_MONOTONIC);
    Json config={{"source_id","controller"},{"config_revision","test"},{"frame","map"},{"simulated",true},{"tick_timeout_ns","1000000000"},
      {"policy",{{"bindings",{{"pose","p1"},{"navcmd","n1"}}},{"roles",{{"pose",{{"max_age_ns","30000000000"},{"max_gap_ns","0"}}}}}}}};
    std::ofstream(cfg)<<config.dump();setenv("NAV_SOURCE_CONFIG",cfg.c_str(),1);
    SourceConfig leaf;leaf.source_id="pose";leaf.source_instance="p1";leaf.boot_id=boot;leaf.simulated=true;leaf.config_revision="test";
    auto b=leaf_basis(leaf,1,"pose",SourceTime{t,0,boot},"");b.reset_ref=ResetRef{"navcmd","n1",1};
    Json pose={{"frame","map"},{"pose",{{"position",{{"x",0},{"y",0},{"z",0}}},{"orientation",{{"x",0},{"y",0},{"z",0},{"w",1}}}}}};attach_basis(pose,b);
    Json context={{"robot_id","r"},{"resource","base"},{"task_id","t"},{"backend_goal_id","g"},{"backend_instance","nav"},{"control_epoch","1"},{"boot_id",boot},{"hard_deadline_ns",std::to_string(t+30000000000ULL)},{"limits",{{"linear_speed_m_s",.2},{"angular_speed_rad_s",.3}}}};
    events={{"initialpose",Json{{"reset_ref",encode_reset_ref(*b.reset_ref)}}.dump()},{"pose",pose.dump()},
      {"goal",Json{{"id","g"},{"x",0},{"y",0},{"execution",context}}.dump()},
      {"path",Json{{"goal_id","g"},{"execution",context},{"poses",Json::array({Json{{"x",0},{"y",0}},Json{{"x",0},{"y",0}}})}}.dump()},
      {bad_port,""},{"tick",""}};cursor=0;outputs.clear();char arg[]="controller";char* argv[]={arg};
    ASSERT_EQ(controller_node_main(1,argv),0);bool aborted=false;
    for(const auto& out:outputs)if(out.first=="goal_status"){auto j=Json::parse(out.second);EXPECT_NE(j.at("state"),"SUCCEEDED");aborted|=j.at("state")=="ABORTED";}
    EXPECT_TRUE(aborted);unsetenv("NAV_SOURCE_CONFIG");unlink(cfg.c_str());rmdir(dir);
  }
}
