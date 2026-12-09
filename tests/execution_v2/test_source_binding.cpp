#include <gtest/gtest.h>
#include <dora_nav/source_binding.hpp>
using namespace dora_nav::source;
Json config(){return {{"source_id","lio"},{"config_revision","c1"},{"frame","map"},{"simulated",true},{"policy",{{"bindings",Json::object()},{"roles",{{"scan",{{"max_age_ns","100"},{"max_gap_ns","10"}}}}}}},{"tick_timeout_ns","100"}};}
Json manifest(){auto n=Json{{"reply_port","reply_lio"},{"source_ids",Json::array({"lio","lio.prediction"})},{"frame","map"},{"config_revision","c1"},{"config_sha256",sha256(config().dump())}};return {{"v",1},{"simulated",true},{"timeout_ns","100"},{"nodes",{{"lio",n}}},{"edges",Json::array()}};}
Json challenge(){return {{"protocol","source.binding/v1"},{"kind","challenge"},{"graph_id","graph"},{"boot_id","boot"},{"manifest_sha256",sha256(manifest().dump())},{"challenge_id","c"},{"deadline_ns","100"}};}
Json install(){auto j=challenge();j.erase("deadline_ns");j["kind"]="install";j["roster"]={{"lio","instance"},{"lio.prediction","instance"}};j["roster_sha256"]=sha256(j["roster"].dump());return j;}
TEST(Binding, PartialInstallNeverReady){
 SourceBootstrap b(manifest(),"lio","instance","boot",config());
 EXPECT_FALSE(b.ready());EXPECT_THROW(b.take_context(),std::exception);
 auto reply=b.on_control(challenge(),1);ASSERT_EQ(reply.size(),1u);EXPECT_EQ(reply[0]["kind"],"hello");
 b.on_control(install(),2);EXPECT_FALSE(b.ready());
 auto a=install();a.erase("roster");a["kind"]="activate";b.on_control(a,3);EXPECT_TRUE(b.ready());
 auto c=b.take_context();EXPECT_EQ(c.policy.bindings.at("lio.prediction"),"instance");
 EXPECT_THROW(b.take_context(),std::exception);
 b.on_control(challenge(),4);EXPECT_TRUE(b.ready()); // retransmitted original challenge
 b.on_control(install(),5);EXPECT_TRUE(b.ready());
}
TEST(Binding, RestartRequiresWholeGraph){
 SourceBootstrap b(manifest(),"lio","instance","boot",config());b.on_control(challenge(),1);
 auto c=challenge();c["graph_id"]="restart";b.on_control(c,2);EXPECT_TRUE(b.failed());EXPECT_FALSE(b.ready());
 b.on_control(challenge(),3);EXPECT_TRUE(b.failed());
}
TEST(Binding, AliasAndWrongPort){
 SourceBootstrap b(manifest(),"lio","instance","boot",config());b.on_control(challenge(),1);
 auto bad=install();bad["roster"]["lio.prediction"]="wrong";bad["roster_sha256"]=sha256(bad["roster"].dump());b.on_control(bad,2);EXPECT_TRUE(b.failed());
 SourceBootstrap timeout(manifest(),"lio","instance","boot",config());timeout.on_control(challenge(),100);EXPECT_TRUE(timeout.failed());
}
TEST(Binding, DigestKnownVector){EXPECT_EQ(sha256("abc"),"ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");}
TEST(Binding, WholeRosterDoesNotAuthorizeUnconfiguredPeers){
 auto cfg=config();cfg["policy"]["bindings"]={{"lidar",nullptr}};
 auto m=manifest();m["nodes"]["lio"]["config_sha256"]=sha256(cfg.dump());
 m["nodes"]["sensor"]={{"reply_port","reply_sensor"},{"source_ids",Json::array({"lidar"})},{"frame","map"},{"config_revision","c1"},{"config_sha256",std::string(64,'a')}};
 m["nodes"]["other"]={{"reply_port","reply_other"},{"source_ids",Json::array({"unrelated"})},{"frame","map"},{"config_revision","c1"},{"config_sha256",std::string(64,'a')}};
 SourceBootstrap b(m,"lio","instance","boot",cfg);
 auto q=challenge();q["manifest_sha256"]=sha256(m.dump());b.on_control(q,1);
 auto i=q;i.erase("deadline_ns");i["kind"]="install";i["roster"]={{"lio","instance"},{"lio.prediction","instance"},{"lidar","lidar-instance"},{"unrelated","other-instance"}};i["roster_sha256"]=sha256(i["roster"].dump());b.on_control(i,2);
 auto a=i;a.erase("roster");a["kind"]="activate";b.on_control(a,3);ASSERT_TRUE(b.ready());
 auto context=b.take_context();EXPECT_EQ(context.policy.bindings.at("lidar"),"lidar-instance");EXPECT_EQ(context.policy.bindings.count("unrelated"),0u);
}
TEST(Binding, NodeSourceIdsInManifestOrder){
 // A node with two sources (a lidar and its built-in IMU) reads which is which from its own manifest entry.
 SourceBootstrap b(manifest(),"lio","instance","boot",config());
 EXPECT_EQ(b.source_ids(),Json::array({"lio","lio.prediction"}));
}
TEST(Binding, ReasonNamesWhyTheBindingEnded){
 SourceBootstrap b(manifest(),"lio","instance","boot",config());
 EXPECT_EQ(b.reason(),"");
 b.abort("source_input_closed_or_stopped");
 EXPECT_TRUE(b.failed());EXPECT_EQ(b.reason(),"source_input_closed_or_stopped");
}
