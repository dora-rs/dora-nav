#pragma once
#include "source_context.hpp"
#include "execution_v2.hpp"
#include "sha256.hpp"
namespace dora_nav::source {
inline void validate_manifest(const Json&m){
 fields(m,{"v","simulated","timeout_ns","nodes","edges"});
 boolean(m.at("simulated"));
 if(!m.at("v").is_number_integer()||m.at("v")!=1||!execution::uint64(m.at("timeout_ns"))||!m.at("nodes").is_object()||m.at("nodes").empty()||m.at("nodes").size()>128||!m.at("edges").is_array())throw std::invalid_argument("manifest");
 std::set<std::string> ports,sources;
 for(auto it=m.at("nodes").begin();it!=m.at("nodes").end();++it){
  id(it.key());const auto&n=it.value();fields(n,{"reply_port","source_ids","frame","config_revision","config_sha256"});
  if(!ports.insert(id(n.at("reply_port"))).second||!n.at("source_ids").is_array()||n.at("source_ids").empty())throw std::invalid_argument("duplicate port/missing sources");
  id(n.at("frame"));id(n.at("config_revision"));execution_v2::validate(Json{{"type","sha256"}},n.at("config_sha256"));
  for(const auto&s:n.at("source_ids"))if(!sources.insert(id(s)).second)throw std::invalid_argument("duplicate source");
 }
}
class SourceBootstrap {
 public:
 SourceBootstrap(Json manifest,std::string node,std::string instance,std::string boot,Json config):manifest_(std::move(manifest)),node_(id(node)),instance_(id(instance)),boot_(id(boot)),config_(std::move(config)){
  validate_manifest(manifest_);hash_=sha256(manifest_.dump());const auto&n=manifest_.at("nodes").at(node_);
  if(n.at("config_sha256")!=sha256(config_.dump())||n.at("source_ids")[0]!=config_.at("source_id")||n.at("frame")!=config_.at("frame")||n.at("config_revision")!=config_.at("config_revision")||manifest_.at("simulated")!=config_.at("simulated"))throw std::invalid_argument("local source template mismatch");
 }
 bool ready()const{return active_&&!failed_;} bool failed()const{return failed_;}
 void abort(const std::string&reason){failed_=true;active_=false;reason_=reason;}
 std::vector<Json> on_control(const Json&raw,uint64_t now){
  if(failed_)return {};
  try {
   if(last_now_&&now<*last_now_)throw std::invalid_argument("clock rollback");last_now_=now;
   const auto msg=execution_v2::parse_message("SourceBinding",raw.dump());
   if(msg.at("boot_id")!=boot_||msg.at("manifest_sha256")!=hash_)throw std::invalid_argument("source scope");
   auto base=msg;for(const auto*k:{"kind","deadline_ns","roster","roster_sha256","node_id","source_instance","reason"})base.erase(k);
   const auto kind=msg.at("kind").get<std::string>();
   if(base_.is_null()){
    if(kind!="challenge")throw std::invalid_argument("challenge required");
    deadline_=execution::uint64(msg.at("deadline_ns"));
    if(now>=deadline_||deadline_-now>execution::uint64(manifest_.at("timeout_ns")))throw std::invalid_argument("startup deadline");
    base_=base;challenge_=msg;
   }else if(base_!=base)throw std::invalid_argument("restart required");
   if(!active_&&now>=deadline_)throw std::invalid_argument("startup timeout");
   if(kind=="abort"){abort(msg.at("reason"));return {};}
   if(kind=="challenge"){
    if(msg!=challenge_)throw std::invalid_argument("conflicting challenge");return {reply("hello")};
   }
   if(kind=="install"){
    const auto roster=msg.at("roster");if(msg.at("roster_sha256")!=sha256(roster.dump()))throw std::invalid_argument("roster hash");
    std::set<std::string> expected;
    for(auto it=manifest_.at("nodes").begin();it!=manifest_.at("nodes").end();++it){std::string owner;
     for(const auto&s:it.value().at("source_ids")){const auto name=id(s);expected.insert(name);const auto inst=id(roster.at(name));if(owner.empty())owner=inst;else if(owner!=inst)throw std::invalid_argument("alias instance");if(it.key()==node_&&inst!=instance_)throw std::invalid_argument("own instance");}
    }
    if(expected.size()!=roster.size()||(!roster_.is_null()&&roster_!=roster))throw std::invalid_argument("roster changed");
    roster_=roster;return {reply("installed")};
   }
   if(kind=="activate"){
    if(roster_.is_null()||msg.at("roster_sha256")!=sha256(roster_.dump()))throw std::invalid_argument("activation before install");
    active_=true;return {reply("activated")};
   }
   throw std::invalid_argument("unexpected control kind");
  }catch(const std::exception&e){abort(e.what());return {};}
 }
 void tick(uint64_t now){if(last_now_&&now<*last_now_)abort("clock rollback");last_now_=now;if(!active_&&deadline_&&now>=deadline_)abort("startup timeout");}
 SourceContext take_context(){
  take();auto cfg=config_;auto selected=Json::object();
  const auto& wanted=cfg.at("policy").at("bindings");if(!wanted.is_object())throw std::invalid_argument("binding template");
  for(auto it=wanted.begin();it!=wanted.end();++it){if(!it.value().is_null())throw std::invalid_argument("startup template must not pin instances");selected[it.key()]=roster_.at(it.key());}
  for(const auto& alias:manifest_.at("nodes").at(node_).at("source_ids"))selected[id(alias)]=instance_;
  cfg["policy"]["bindings"]=selected;return source_context_from_json(cfg,instance_,boot_);
 }
 SourceConfig take_leaf_config(){take();return source_config_from_json(config_,instance_,boot_);}
 const Json& roster()const{return roster_;}
 // This node's source IDs in manifest order; the first is its config's source_id (a lidar with a built-in IMU: the IMU second).
 const Json& source_ids()const{return manifest_.at("nodes").at(node_).at("source_ids");}
 // Why the binding ended (abort reason), empty while it has not.
 const std::string& reason()const{return reason_;}
 private:
 void take(){if(!ready()||taken_)throw std::invalid_argument("source context unavailable/already taken");taken_=true;}
 Json reply(const std::string&kind)const{auto r=base_;r["kind"]=kind;r["node_id"]=node_;r["source_instance"]=instance_;if(kind!="hello")r["roster_sha256"]=sha256(roster_.dump());return r;}
 Json manifest_,config_,base_,challenge_,roster_;std::string node_,instance_,boot_,hash_,reason_;std::optional<uint64_t>last_now_;uint64_t deadline_=0;bool active_=false,failed_=false,taken_=false;
};
}
