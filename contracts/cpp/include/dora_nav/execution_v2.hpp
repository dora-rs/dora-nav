#pragma once
// Private execution validation, not authorization or the public SDK codec.
#include "execution_contract.hpp"
#include "execution_v2_schema.hpp"
#include <set>
#include <vector>
namespace dora_nav::execution_v2 {
using Json=nlohmann::json;
using execution::uint64;
inline const Json& schema(){static const Json s=Json::parse(schema_text);return s;}
inline bool same(const Json&a,const Json&b){
  // nlohmann integer storage signedness is not a wire distinction.
  return ((a.is_number_integer()&&b.is_number_integer())||a.type()==b.type())&&a==b;
}
inline Json strict_loads(const std::string&raw){
  if(raw.size()>65507)throw std::invalid_argument("wire size");
  std::vector<std::set<std::string>> keys;
  return Json::parse(raw,[&](int depth,Json::parse_event_t ev,Json&v){
    if(depth>64)throw std::invalid_argument("JSON nesting limit");
    if(ev==Json::parse_event_t::object_start)keys.emplace_back();
    if(ev==Json::parse_event_t::key&&!keys.back().insert(v.get<std::string>()).second)throw std::invalid_argument("duplicate key");
    if(ev==Json::parse_event_t::object_end)keys.pop_back();
    return true;
  });
}
inline const Json& path(const Json&v,const std::string&p){
  const Json* at=&v;size_t start=0,end;
  do {end=p.find('.',start);at=&at->at(p.substr(start,end==std::string::npos?end:end-start));start=end+1;} while(end!=std::string::npos);
  return *at;
}
inline void semantic(const std::string&kind,const Json&v);
inline void validate(const Json&rule,const Json&v){
  if(rule.contains("ref")){const auto name=rule.at("ref").get<std::string>();validate(schema().at(name),v);semantic(name,v);return;}
  if(rule.contains("one_of")){
    for(const auto&r:rule.at("one_of"))try {validate(r,v);return;}catch(const std::exception&){}
    throw std::invalid_argument("message variant");
  }
  bool good=true;
  if(rule.contains("enum")){
    good=false;for(const auto&i:rule.at("enum"))good=good||same(v,i);
  }else if(rule.contains("fields")){
    const auto&required=rule.at("fields");const auto optional=rule.value("optional",Json::object());
    if(!v.is_object())throw std::invalid_argument("object required");
    for(auto it=required.begin();it!=required.end();++it)if(!v.contains(it.key()))throw std::invalid_argument("missing field");
    for(auto it=v.begin();it!=v.end();++it){
      if(required.contains(it.key()))validate(required.at(it.key()),it.value());
      else if(optional.contains(it.key()))validate(optional.at(it.key()),it.value());
      else throw std::invalid_argument("unexpected field");
    }
  }else if(rule.contains("map")){
    if(!v.is_object()||v.size()>rule.at("max").get<size_t>())throw std::invalid_argument("map");
    for(auto it=v.begin();it!=v.end();++it){if(!execution::identifier(it.key()))throw std::invalid_argument("map key");validate(rule.at("map"),it.value());}
  }else {
    const auto kind=rule.at("type").get<std::string>();
    if(kind=="u64")good=uint64(v)>=rule.value("min",uint64_t(0));
    else if(kind=="id")good=execution::identifier(v);
    else if(kind=="sha256"){
      good=v.is_string();if(good){const auto&s=v.get_ref<const std::string&>();good=s.size()==64&&s.find_first_not_of("0123456789abcdef")==std::string::npos;}
    }else if(kind=="text")good=v.is_string()&&!v.get_ref<const std::string&>().empty()&&v.get_ref<const std::string&>().size()<=rule.value("max",size_t(1024));
    else if(kind=="bool")good=v.is_boolean();
    else if(kind=="null")good=v.is_null();
    else if(kind=="number")good=v.is_number()&&std::isfinite(v.get<double>())&&v.get<double>()>=rule.value("min",-std::numeric_limits<double>::infinity());
    else if(kind!="json")good=false;
  }
  if(!good)throw std::invalid_argument("invalid wire value");
  if(rule.contains("checks"))for(const auto&c:rule.at("checks")){
    const auto&a=path(v,c[1]);const auto&b=path(v,c[2]);const auto op=c[0].get<std::string>();
    if(!(op=="eq"?same(a,b):op=="lt"?uint64(a)<uint64(b):uint64(a)<=uint64(b)))throw std::invalid_argument("inconsistent fields");
  }
}
inline void semantic(const std::string&kind,const Json&v){
  if(kind=="SourceTime"&&uint64(v.at("value_ns"))>UINT64_MAX-uint64(v.at("uncertainty_ns")))throw std::invalid_argument("source upper overflow");
  if(kind=="FenceAck"){
    const auto&r=v.at("request");const auto&receipt=v.at("receipt");
    if(r.at("kind")=="retire"){
      // json != json: `std::string != json` does not compile as C++20 with nlohmann_json 3.11
      if(!receipt.value("retired",false)||Json(receipt.value("backend_goal_id",std::string()))!=r.at("backend_goal_id"))throw std::invalid_argument("retire receipt");
    }else if(!receipt.value("revoked",false))throw std::invalid_argument("revoke receipt");
  }
  if(kind=="FenceContext")semantic("FenceAck",v.at("ack"));
  if(kind=="DriverFeedback"&&v.at("armed")!=(v.at("authorization").at("state")=="armed"))throw std::invalid_argument("armed mirror");
}
inline Json parse_message(const std::string&kind,const std::string&raw){auto v=strict_loads(raw);validate(schema().at(kind),v);semantic(kind,v);return v;}
inline void finite_tree(const Json&v,size_t depth=0){
  if(depth>64)throw std::invalid_argument("JSON nesting limit");
  if(v.is_number()&&!std::isfinite(v.get<double>()))throw std::invalid_argument("non-finite JSON");
  if(v.is_array()||v.is_object())for(const auto&i:v)finite_tree(i,depth+1);
}
inline std::string encode_message(const std::string&kind,const Json&v){finite_tree(v);return parse_message(kind,v.dump()).dump();}
inline Json parse_binding(const Json&v){return parse_message("Binding",v.dump());}
} // namespace dora_nav::execution_v2
