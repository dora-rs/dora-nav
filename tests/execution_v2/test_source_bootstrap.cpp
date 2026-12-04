#include <gtest/gtest.h>
#include <dora_nav/source_dora.hpp>
using namespace dora_nav::source;
namespace {struct Event{std::string first,second;DoraEventType type=DoraEventType_Input;};std::vector<Event> events,outputs;size_t cursor=0;}
extern "C" void* dora_next_event(void*){return cursor<events.size()?&events[cursor++]:nullptr;}
extern "C" DoraEventType read_dora_event_type(void*p){return static_cast<Event*>(p)->type;}
extern "C" void read_dora_input_id(void*p,char**s,size_t*n){auto*e=static_cast<Event*>(p);if(e->type!=DoraEventType_Input){*s=nullptr;*n=0;return;}auto&v=e->first;*s=v.data();*n=v.size();}
extern "C" void read_dora_input_data(void*p,char**s,size_t*n){auto&v=static_cast<Event*>(p)->second;*s=v.data();*n=v.size();}
extern "C" int dora_send_output(void*,const char*p,size_t n,const char*d,size_t l){outputs.push_back({std::string(p,n),std::string(d,l)});return 0;}
extern "C" void free_dora_event(void*){}
Json bootstrap_config(){return {{"source_id","node"},{"config_revision","c"},{"frame","map"},{"simulated",true},{"policy",{{"bindings",Json::object()},{"roles",{{"scan",{{"max_age_ns","100"},{"max_gap_ns","10"}}}}}}},{"tick_timeout_ns","100"}};}
TEST(Bootstrap,NoPreinstallMeasurements){
 const auto c=bootstrap_config();Json m={{"v",1},{"simulated",true},{"timeout_ns","100"},{"nodes",{{"node",{{"reply_port","reply_node"},{"source_ids",Json::array({"node"})},{"frame","map"},{"config_revision","c"},{"config_sha256",sha256(c.dump())}}}}},{"edges",Json::array()}};
 SourceBootstrap b(m,"node","instance","boot",c);Json q={{"protocol","source.binding/v1"},{"graph_id","graph"},{"boot_id","boot"},{"manifest_sha256",sha256(m.dump())},{"challenge_id","q"},{"kind","challenge"},{"deadline_ns","100"}};
 auto i=q;i.erase("deadline_ns");i["kind"]="install";i["roster"]={{"node","instance"}};i["roster_sha256"]=sha256(i["roster"].dump());auto a=i;a.erase("roster");a["kind"]="activate";
 events={{"pose","old"},{"source_control",q.dump()},{"pose","old2"},{"source_control",i.dump()},{"source_control",a.dump()},{"pose","new"}};cursor=0;outputs.clear();
 await_source_activation(nullptr,b,100,[]{return uint64_t(1);});ASSERT_TRUE(b.ready());EXPECT_EQ(outputs.size(),3u);
 auto* ev=next_source_event(nullptr,&b,[]{return uint64_t(2);});ASSERT_NE(ev,nullptr);EXPECT_EQ(static_cast<Event*>(ev)->second,"new");
 auto abort=a;abort.erase("roster_sha256");abort["kind"]="abort";abort["reason"]="restart";
 events={{"source_control",abort.dump()},{"pose","late"}};cursor=0;
 EXPECT_EQ(next_source_event(nullptr,&b,[]{return uint64_t(3);}),nullptr);EXPECT_FALSE(b.ready());
}
TEST(Bootstrap,NoControlOrBadConfigFailsClosed){
 auto c=bootstrap_config();Json m={{"v",1},{"simulated",true},{"timeout_ns","100"},{"nodes",{{"node",{{"reply_port","reply_node"},{"source_ids",Json::array({"node"})},{"frame","map"},{"config_revision","c"},{"config_sha256",sha256(c.dump())}}}}},{"edges",Json::array()}};
 SourceBootstrap b(m,"node","instance","boot",c);events={{"tick",""}};cursor=0;
 EXPECT_THROW(await_source_activation(nullptr,b,100,[]{return uint64_t(100);}),std::exception);
 c["simulated"]=false;EXPECT_THROW(SourceBootstrap(m,"node","i","boot",c),std::exception);
 events={{"pose","legacy"}};cursor=0;EXPECT_NE(next_source_event(nullptr,nullptr),nullptr);
}

TEST(Bootstrap,InputClosedWithoutIdAborts){
 for(auto type:{DoraEventType_InputClosed,DoraEventType_Stop,DoraEventType_Error,DoraEventType_Unknown})for(bool active:{false,true}){
  const auto c=bootstrap_config();Json m={{"v",1},{"simulated",true},{"timeout_ns","100"},{"nodes",{{"node",{{"reply_port","reply_node"},{"source_ids",Json::array({"node"})},{"frame","map"},{"config_revision","c"},{"config_sha256",sha256(c.dump())}}}}},{"edges",Json::array()}};
  SourceBootstrap b(m,"node","instance","boot",c);Json q={{"protocol","source.binding/v1"},{"graph_id","graph"},{"boot_id","boot"},{"manifest_sha256",sha256(m.dump())},{"challenge_id","q"},{"kind","challenge"},{"deadline_ns","100"}};
  auto i=q;i.erase("deadline_ns");i["kind"]="install";i["roster"]={{"node","instance"}};i["roster_sha256"]=sha256(i["roster"].dump());auto a=i;a.erase("roster");a["kind"]="activate";
  events={{"source_control",q.dump()},{"source_control",i.dump()},{"source_control",a.dump()}};cursor=0;
  if(active){await_source_activation(nullptr,b,100,[]{return uint64_t(1);});events={{"","",type},{"pose","late"}};cursor=0;EXPECT_EQ(next_source_event(nullptr,&b,[]{return uint64_t(2);}),nullptr);}
  else{events.insert(events.begin(),{"","",type});EXPECT_THROW(await_source_activation(nullptr,b,100,[]{return uint64_t(1);}),std::exception);}
  EXPECT_TRUE(b.failed());EXPECT_FALSE(b.ready());
 }
}
