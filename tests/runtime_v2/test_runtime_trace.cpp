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
