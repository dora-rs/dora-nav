#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <dora_nav/runtime_trace.hpp>
#include <dora_nav/runtime_test_hook.hpp>
using nlohmann::json;
TEST(RuntimeTrace,OffByDefault){unsetenv("NAV_TEST_TRACE_PATH");dora_nav::runtime_test::TraceSink sink;EXPECT_FALSE(sink.enabled());EXPECT_TRUE(sink.write({{"seq","1"}}));}
TEST(RuntimeTrace,ActualReceiveAndOverflow){auto path=std::filesystem::temp_directory_path()/(std::string("p4a-trace-")+std::to_string(getpid()));
  setenv("NAV_TEST_TRACE_PATH",path.c_str(),1);{dora_nav::runtime_test::TraceSink sink(200);EXPECT_TRUE(sink.write({{"seq","1"}}));EXPECT_FALSE(sink.write({{"padding",std::string(300,'x')}}));}
  EXPECT_TRUE(std::filesystem::exists(path));EXPECT_TRUE(std::filesystem::exists(path.string()+".incomplete"));std::filesystem::remove(path);std::filesystem::remove(path.string()+".incomplete");unsetenv("NAV_TEST_TRACE_PATH");}
TEST(RuntimeHook,RequiresAllThreeGates){auto dir=std::filesystem::temp_directory_path()/(std::string("p4a-hook-")+std::to_string(getpid()));std::filesystem::create_directory(dir);auto cfg=dir/"config.json",trigger=dir/"trigger";
  std::ofstream(cfg)<<json{{"simulated",true},{"pause_ns",200000000},{"trigger_path",trigger.string()}};setenv("NAV_RUNTIME_FAULT_CONFIG",cfg.c_str(),1);
  dora_nav::runtime_test::PauseHook hook;int pauses=0;auto wait=[&](uint64_t n){EXPECT_EQ(n,200000000);++pauses;};
  EXPECT_FALSE(hook.pause_once("tick",1,true,wait));std::ofstream(trigger)<<"arm";
  EXPECT_FALSE(hook.pause_once("tick",2,false,wait));EXPECT_FALSE(hook.pause_once("cloud",3,true,wait));
#ifdef NAV_RUNTIME_TEST_HOOKS
  EXPECT_TRUE(hook.pause_once("tick",4,true,wait));EXPECT_EQ(pauses,1);
#else
  EXPECT_FALSE(hook.pause_once("tick",4,true,wait));EXPECT_EQ(pauses,0);
#endif
  EXPECT_FALSE(hook.pause_once("tick",5,true,wait));std::filesystem::remove_all(dir);unsetenv("NAV_RUNTIME_FAULT_CONFIG");}
TEST(RuntimeHook,PauseLengthComesFromConfigWithinBound){
  auto dir=std::filesystem::temp_directory_path()/(std::string("p4b-hook-")+std::to_string(getpid()));std::filesystem::create_directory(dir);
  auto cfg=dir/"config.json",trigger=dir/"trigger";std::ofstream(trigger)<<"arm";setenv("NAV_RUNTIME_FAULT_CONFIG",cfg.c_str(),1);
  for(uint64_t pause:{800000000ULL,0ULL,2000000001ULL}){
    std::ofstream(cfg)<<json{{"simulated",true},{"pause_ns",pause},{"trigger_path",trigger.string()}};
    dora_nav::runtime_test::PauseHook hook;uint64_t waited=0;auto wait=[&](uint64_t n){waited=n;};
    const bool paused=hook.pause_once("tick",1,true,wait);
#ifdef NAV_RUNTIME_TEST_HOOKS
    const bool allowed=pause>0&&pause<=2000000000ULL;EXPECT_EQ(paused,allowed)<<pause;EXPECT_EQ(waited,allowed?pause:0)<<pause;
#else
    EXPECT_FALSE(paused);EXPECT_EQ(waited,0u);
#endif
  }
  std::filesystem::remove_all(dir);unsetenv("NAV_RUNTIME_FAULT_CONFIG");}
TEST(RuntimeHook,DelayedPathPreservesBytesAndRequiresExplicitRelease){
  auto dir=std::filesystem::temp_directory_path()/(std::string("p4a-path-")+std::to_string(getpid()));std::filesystem::create_directory(dir);
  auto cfg=dir/"config.json",trigger=dir/"hold",release=dir/"release";
  std::ofstream(cfg)<<json{{"simulated",true},{"trigger_path",trigger.string()},{"release_path",release.string()},{"max_hold_ns",2000000000ULL}};
  setenv("NAV_RUNTIME_PATH_FAULT_CONFIG",cfg.c_str(),1);
  dora_nav::runtime_test::DelayedPathHook hook;
  const std::string wire="{\"goal_id\":\"old\",\"poses\":[]}";json ref={{"seq","1"}};
  EXPECT_EQ(hook.step(wire,ref,1),wire);std::ofstream(trigger)<<"hold";
#ifdef NAV_RUNTIME_TEST_HOOKS
  EXPECT_FALSE(hook.step(wire,ref,2));EXPECT_FALSE(hook.step(std::string("new path"),json{{"seq","2"}},3));
  std::ofstream(release)<<"release";EXPECT_EQ(hook.step(std::nullopt,json(),4),wire);
  EXPECT_EQ(hook.step(std::string("later"),json(),5),"later");
#else
  EXPECT_EQ(hook.step(wire,ref,2),wire);
#endif
  std::filesystem::remove_all(dir);unsetenv("NAV_RUNTIME_PATH_FAULT_CONFIG");
}
// Pause-gap attribution needs each producer publish time (Orin P4A shakedown 1). This is the first
// runtime_trace call in this process, so its static sink opens this path.
TEST(RuntimeTrace,SendRecordsTheSourceIdentityOfThePublishedMessage){
  auto path=std::filesystem::temp_directory_path()/(std::string("p4a-send-")+std::to_string(getpid()));std::filesystem::remove(path);
  setenv("NAV_TEST_TRACE_PATH",path.c_str(),1);setenv("NAV_TEST_NODE_ID","loc_trust",1);
  json msg={{"status",0},{"basis",{{"source_id","loc_trust"},{"source_instance","i"},{"generation","1"},{"seq","7"}}}};
  dora_nav::runtime_test::trace_send("status",msg.dump(),42);
  std::ifstream in(path);std::string line;ASSERT_TRUE(std::getline(in,line));auto e=json::parse(line);
  EXPECT_EQ(e["kind"],"source_send");EXPECT_EQ(e["port"],"status");EXPECT_EQ(e["node"],"loc_trust");EXPECT_EQ(e["at_ns"],42);
  EXPECT_EQ(e["source_id"],"loc_trust");EXPECT_EQ(e["source_instance"],"i");EXPECT_EQ(e["generation"],"1");EXPECT_EQ(e["seq"],"7");
  // P4B shakedown 1: an invalid basis is traced with its own reason (the sink is process-static, so this test owns it).
  json invalid={{"frame","odom"},{"basis",{{"source_id","super_lio"},{"seq","3"},{"valid",false},{"reason","unproven_filter_boundary"}}}};
  dora_nav::runtime_test::trace_receive("odom",invalid.dump(),43);
  ASSERT_TRUE(std::getline(in,line));e=json::parse(line);
  EXPECT_EQ(e["valid"],false);EXPECT_EQ(e["reason"],"unproven_filter_boundary");EXPECT_FALSE(e.contains("message_reason"));
  // P4B shakedown 4 cusp: one hdl map_pose breached loc_trust's max_std; a correction's quality is traced with it.
  json pose={{"status","CORRECTED"},{"fitness",.004},{"std_xy",1.2},{"std_yaw_deg",3.5},{"basis",{{"source_id","hdl"},{"seq","210"}}}};
  dora_nav::runtime_test::trace_receive("map_pose",pose.dump(),44);
  ASSERT_TRUE(std::getline(in,line));e=json::parse(line);
  EXPECT_EQ(e["message_status"],"CORRECTED");EXPECT_EQ(e["message_fitness"],.004);EXPECT_EQ(e["message_std_xy"],1.2);EXPECT_EQ(e["message_std_yaw_deg"],3.5);
  dora_nav::runtime_test::trace_receive("trust",json({{"status",0},{"basis",{{"source_id","loc_trust"},{"seq","8"}}}}).dump(),45);
  ASSERT_TRUE(std::getline(in,line));e=json::parse(line);
  EXPECT_FALSE(e.contains("message_status"));   // only corrections carry quality: the 50 Hz status stream stays small
  EXPECT_FALSE(std::getline(in,line));std::filesystem::remove(path);unsetenv("NAV_TEST_TRACE_PATH");unsetenv("NAV_TEST_NODE_ID");}
