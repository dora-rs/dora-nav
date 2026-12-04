#pragma once
#include "execution_contract.hpp"
#include <set>
#include <string_view>
#include <vector>
namespace dora_nav::source {
using Json=nlohmann::json;
inline void fields(const Json& j,std::initializer_list<const char*> names) {
  if(!j.is_object()||j.size()!=names.size()) throw std::invalid_argument("source fields");
  for(auto name:names) if(!j.contains(name))throw std::invalid_argument("missing source field");
}
inline std::string id(const Json& j) {
  if(!execution::identifier(j))throw std::invalid_argument("source identifier");
  return j.get<std::string>();
}
inline bool boolean(const Json& j) {
  if(!j.is_boolean())throw std::invalid_argument("source bool"); return j.get<bool>();
}
struct ResetRef {std::string source_id,source_instance; uint64_t seq=0;};
inline ResetRef parse_reset_ref(const Json& j) {
  fields(j,{"source_id","source_instance","seq"});
  return {id(j.at("source_id")),id(j.at("source_instance")),execution::uint64(j.at("seq"))};
}
inline Json encode_reset_ref(const ResetRef& r) {
  return {{"source_id",r.source_id},{"source_instance",r.source_instance},{"seq",std::to_string(r.seq)}};
}
inline bool same_reset(const ResetRef& a,const ResetRef& b) {
  return a.source_id==b.source_id&&a.source_instance==b.source_instance&&a.seq==b.seq;
}
// Reject duplicates before nlohmann's DOM parser would overwrite their values.
inline Json parse_json_strict(std::string_view input,size_t max_bytes=65536) {
  if(input.size()>max_bytes)throw std::invalid_argument("source metadata too large");
  std::vector<std::set<std::string>> keys;
  return Json::parse(input,[&](int depth,Json::parse_event_t event,Json& value) {
    if(depth>32)throw std::invalid_argument("source nesting");
    if(event==Json::parse_event_t::object_start)keys.emplace_back();
    if(event==Json::parse_event_t::key && !keys.back().insert(value.get<std::string>()).second)
      throw std::invalid_argument("duplicate source key");
    if(event==Json::parse_event_t::object_end)keys.pop_back();
    return true;
  });
}
}
