#pragma once
#include "source_config.hpp"
namespace dora_nav::source {
// Consumers use an explicit startup binding table, never first-message trust.
inline SourcePolicy parse_policy(const Json& j,const std::string& boot,bool simulated) {
  fields(j,{"bindings","roles"});SourcePolicy p;p.boot_id=boot;p.simulated=simulated;
  if(!j.at("bindings").is_object()||!j.at("roles").is_object()||j.at("roles").empty())throw std::invalid_argument("source policy");
  for(auto it=j.at("bindings").begin();it!=j.at("bindings").end();++it)p.bindings[id(it.key())]=id(it.value());
  for(auto it=j.at("roles").begin();it!=j.at("roles").end();++it) {
    fields(it.value(),{"max_age_ns","max_gap_ns"});
    auto age=execution::uint64(it.value().at("max_age_ns"));if(!age)throw std::invalid_argument("zero age");
    p.roles[id(it.key())]={age,execution::uint64(it.value().at("max_gap_ns"))};
  }
  return p;
}
struct SourceContext {SourceConfig output;SourcePolicy policy;uint64_t tick_timeout_ns=0;std::map<std::string,std::string> input_frames;};
inline SourceContext source_context_from_json(Json j,const std::string& instance,const std::string& boot) {
  auto input_frames=j.contains("input_frames")?j.at("input_frames"):Json::object();j.erase("input_frames");
  fields(j,{"source_id","config_revision","frame","simulated","policy","tick_timeout_ns"});
  SourceContext c;
  if(!input_frames.is_object())throw std::invalid_argument("input_frames must be an object");
  for(auto it=input_frames.begin();it!=input_frames.end();++it)c.input_frames[id(it.key())]=id(it.value());
  c.output.source_id=id(j.at("source_id"));c.output.config_revision=id(j.at("config_revision"));
  c.output.frame=id(j.at("frame"));c.output.simulated=boolean(j.at("simulated"));
  c.output.boot_id=boot;c.output.source_instance=instance;
  c.policy=parse_policy(j.at("policy"),c.output.boot_id,c.output.simulated);
  c.policy.bindings[c.output.source_id]=c.output.source_instance;
  c.tick_timeout_ns=execution::uint64(j.at("tick_timeout_ns"));return c;
}
inline std::optional<SourceContext> source_context_from_env() {
  const char* path=std::getenv("NAV_SOURCE_CONFIG");if(!path||!*path)return {};
  std::ifstream in(path);if(!in)throw std::invalid_argument("NAV_SOURCE_CONFIG unreadable");
  auto j=parse_json_strict(std::string((std::istreambuf_iterator<char>(in)),{}));
  static const auto instance=kernel_id("/proc/sys/kernel/random/uuid");
  return source_context_from_json(j,instance,kernel_id("/proc/sys/kernel/random/boot_id"));
}
}
