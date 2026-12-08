// Pipe-only harness: the production bootstrap and execution gate, no Dora ABI.
#include "execution_v2.h"
#include "dora_nav/source_binding.hpp"
#include <iostream>
using J=nlohmann::json;
int main(){
 std::map<std::string,std::unique_ptr<dora_nav::source::SourceBootstrap>> peers;
 std::unique_ptr<cmd_gate_dora::ExecutionGateV2> gate;J cfg,manifest;std::string boot,own;
 std::string line;while(std::getline(std::cin,line))try{
  auto x=dora_nav::execution_v2::strict_loads(line);auto op=x.at("op").get<std::string>();uint64_t now=x.value("now",uint64_t(0));J result=J::object();cmd_gate_dora::GateActions a;
  if(op=="init"){
   cfg=x.at("config");manifest=x.at("manifest");boot=x.at("boot");own=x.at("instances").at("cmd_gate");
   for(auto it=manifest.at("nodes").begin();it!=manifest.at("nodes").end();++it)if(it.key()!="chassis"&&it.key()!="navcmd")peers[it.key()]=std::make_unique<dora_nav::source::SourceBootstrap>(manifest,it.key(),x.at("instances").at(it.key()),boot,x.at("templates").at(it.key()));
  }else if(op=="source"){
   auto node=x.at("node").get<std::string>();auto&p=*peers.at(node);result["source_replies"]=p.on_control(x.at("value"),now);
   if(node=="cmd_gate"&&p.ready()&&!gate){
    auto context=p.take_context();auto&b=cfg["binding"];b["boot_id"]=boot;b["gate_instance"]=own;b["backend_instance"]=p.roster().at(cfg.at("backend_source").get<std::string>());b["graph_id"]=b["backend_instance"];b["driver_instance"]=p.roster().at(cfg.at("driver_source").get<std::string>());cfg["source_policy"]["bindings"]=context.policy.bindings;
    for(auto role:{"system","linear_motion","yaw_motion"}){auto&s=cfg["window"]["sources"][role];s["source_instance"]=p.roster().at(s.at("source_id").get<std::string>());}
    gate=std::make_unique<cmd_gate_dora::ExecutionGateV2>(cfg,own);
   }
   if(node=="cmd_gate"&&p.failed()&&gate)a=gate->stop("source_failed",now);
  }else if(gate){
   if(op=="control")a=gate->on_control(x.at("value"),now);
   else if(op=="feedback")a=gate->on_feedback(x.at("value"),now);
   else if(op=="localization")a=gate->on_localization(x.at("value"),now);
   else if(op=="tick")a=gate->tick(now);
   else if(op=="stop")a=gate->stop("probe_restart",now);
   else if(op=="cancel")a=gate->cancel_target(x.at("value"),now);
   else if(op=="motion"){auto v=x.at("velocity");a=gate->filter({v.at("vx"),0.,v.at("wz")},x.at("context"),now);}
   else if(op!="state")throw std::invalid_argument("probe operation");
  }
  result["commands"]=a.driver_commands;result["replies"]=a.relay_replies;result["cancels"]=a.cancels;result["state"]=gate?gate->state():J();std::cout<<result.dump()<<std::endl;
 }catch(const std::exception&e){std::cout<<J{{"probe_error",e.what()}}.dump()<<std::endl;}
}
