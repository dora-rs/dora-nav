#pragma once
#include "source_basis.hpp"
#include <charconv>
#include <cstdlib>
#include <fstream>
#include <ctime>
namespace dora_nav::source {
struct SourceConfig {
  std::string source_id,source_instance,boot_id,config_revision,frame;
  bool simulated=false;
  std::optional<uint64_t> sample_delay_bound_ns;
  uint64_t clock_step_bound_ns=0;
  ClockMapping mapping;
};
inline uint64_t clock_ns(clockid_t clock) {
  timespec t{};if(clock_gettime(clock,&t)!=0||t.tv_sec<0)throw std::runtime_error("clock unavailable");
  return uint64_t(t.tv_sec)*1000000000+uint64_t(t.tv_nsec);
}
inline std::string kernel_id(const char* file) {
  std::ifstream in(file);std::string value;if(!(in>>value))throw std::runtime_error("kernel identity unavailable");return id(value);
}
inline SourceConfig source_config_from_json(const Json& j,const std::string& instance,const std::string& boot) {
  fields(j,{"source_id","config_revision","frame","simulated","sample_delay_bound_ns","clock_step_bound_ns","mapping"});
  SourceConfig c;c.source_id=id(j.at("source_id"));c.config_revision=id(j.at("config_revision"));c.frame=id(j.at("frame"));
  c.source_instance=instance;
  c.boot_id=boot;c.simulated=boolean(j.at("simulated"));
  if(!j.at("sample_delay_bound_ns").is_null())c.sample_delay_bound_ns=execution::uint64(j.at("sample_delay_bound_ns"));
  c.clock_step_bound_ns=execution::uint64(j.at("clock_step_bound_ns"));
  const auto& m=j.at("mapping");fields(m,{"input_domain","offset_ns","uncertainty_ns","valid_lower_ns","valid_upper_ns","verified"});
  const auto offset=m.at("offset_ns").get<std::string>();int64_t parsed=0;
  auto r=std::from_chars(offset.data(),offset.data()+offset.size(),parsed);
  if(r.ec!=std::errc{}||r.ptr!=offset.data()+offset.size()||std::to_string(parsed)!=offset)throw std::invalid_argument("mapping offset");
  c.mapping={id(m.at("input_domain")),c.boot_id,parsed,execution::uint64(m.at("uncertainty_ns")),
    execution::uint64(m.at("valid_lower_ns")),execution::uint64(m.at("valid_upper_ns")),boolean(m.at("verified"))};
  return c;
}
inline std::optional<SourceConfig> source_config_from_env() {
  const char* path=std::getenv("NAV_SOURCE_CONFIG");if(!path||!*path)return {};
  std::ifstream in(path);if(!in)throw std::invalid_argument("NAV_SOURCE_CONFIG unreadable");
  auto j=parse_json_strict(std::string((std::istreambuf_iterator<char>(in)),{}));
  static const auto instance=kernel_id("/proc/sys/kernel/random/uuid");
  return source_config_from_json(j,instance,kernel_id("/proc/sys/kernel/random/boot_id"));
}
inline Basis invalid_basis(const SourceConfig& c,uint64_t seq,const std::string& reason) {
  Basis b;b.source_id=c.source_id;b.source_instance=c.source_instance;b.boot_id=c.boot_id;b.seq=seq;
  b.config_revision=c.config_revision;b.simulated=c.simulated;b.reason=reason;return b;
}
inline Basis leaf_basis(const SourceConfig& c,uint64_t seq,const std::string& role,std::optional<SourceTime> time,const std::string& reason) {
  auto b=invalid_basis(c,seq,reason);if(!time||time->clock_domain!=c.boot_id)return b;
  auto d=summarize(role,c.source_id,c.source_instance,0,seq,{*time});if(!d)return b;
  b.valid=true;b.reason="";b.source_timestamp=time;b.dependencies={*d};return b;
}
inline void attach_basis(Json& j,const Basis& b) {
  j["basis"]=encode_basis(b);j["source_id"]=b.source_id;j["source_timestamp"]=b.source_timestamp?encode_time(*b.source_timestamp):Json(nullptr);
  j["valid"]=b.valid;j["simulated"]=b.simulated;
}
}
