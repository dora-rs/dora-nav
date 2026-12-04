#pragma once
#include "reset_ref.hpp"
#include <array>
#include <cstring>
#include <map>
#include <utility>

namespace dora_nav::source {
struct SourceTime {uint64_t value_ns=0,uncertainty_ns=0; std::string clock_domain;};
inline bool bounded(const SourceTime& t) {
  return !t.clock_domain.empty()&&t.uncertainty_ns<=t.value_ns&&t.uncertainty_ns<=UINT64_MAX-t.value_ns;
}
inline uint64_t lower(const SourceTime& t) {
  if(!bounded(t))throw std::invalid_argument("source interval");return t.value_ns-t.uncertainty_ns;
}
inline uint64_t upper(const SourceTime& t) {
  if(!bounded(t))throw std::invalid_argument("source interval");return t.value_ns+t.uncertainty_ns;
}
inline std::optional<SourceTime> interval(uint64_t lo,uint64_t hi,const std::string& boot) {
  if(lo>hi||boot.empty())return {};
  auto mid=lo+(hi-lo)/2, radius=hi-mid;
  if(radius>mid||radius>UINT64_MAX-mid)return {};
  return SourceTime{mid,radius,boot};
}
inline std::optional<SourceTime> cover(const std::vector<SourceTime>& times,const std::string& boot) {
  if(times.empty())return {};uint64_t lo=UINT64_MAX,hi=0;
  for(const auto& t:times) {
    if(!bounded(t)||t.clock_domain!=boot)return {};
    lo=std::min(lo,lower(t));hi=std::max(hi,upper(t));
  }
  return interval(lo,hi,boot);
}
inline bool contains(const SourceTime& outer,const SourceTime& inner) {
  return bounded(outer)&&bounded(inner)&&outer.clock_domain==inner.clock_domain&&lower(outer)<=lower(inner)&&upper(outer)>=upper(inner);
}
inline SourceTime parse_time(const Json& j) {
  fields(j,{"value_ns","uncertainty_ns","clock_domain"});
  SourceTime t{execution::uint64(j.at("value_ns")),execution::uint64(j.at("uncertainty_ns")),id(j.at("clock_domain"))};
  if(!bounded(t))throw std::invalid_argument("source time overflow");return t;
}
inline Json encode_time(const SourceTime& t) {
  return {{"value_ns",std::to_string(t.value_ns)},{"uncertainty_ns",std::to_string(t.uncertainty_ns)},{"clock_domain",t.clock_domain}};
}
struct Dependency {
  std::string role,source_id,source_instance;
  uint64_t generation=0,first_seq=0,last_seq=0;
  SourceTime source_timestamp,first_timestamp,last_timestamp;
  uint64_t max_gap_ns=0; bool complete=false;
};
struct Basis {
  std::string source_id,source_instance;uint64_t generation=0,seq=0;
  std::string boot_id;bool simulated=false,valid=false;
  std::string reason,config_revision;
  std::optional<ResetRef> reset_ref;
  std::optional<SourceTime> source_timestamp;
  std::vector<Dependency> dependencies;
};
inline Json encode_dependency(const Dependency& d) {
  return {{"role",d.role},{"source_id",d.source_id},{"source_instance",d.source_instance},
    {"generation",std::to_string(d.generation)},{"first_seq",std::to_string(d.first_seq)},{"last_seq",std::to_string(d.last_seq)},
    {"source_timestamp",encode_time(d.source_timestamp)},{"first_timestamp",encode_time(d.first_timestamp)},
    {"last_timestamp",encode_time(d.last_timestamp)},{"max_gap_ns",std::to_string(d.max_gap_ns)},{"complete",d.complete}};
}
inline Dependency parse_dependency(const Json& j) {
  fields(j,{"role","source_id","source_instance","generation","first_seq","last_seq","source_timestamp","first_timestamp","last_timestamp","max_gap_ns","complete"});
  Dependency d{id(j.at("role")),id(j.at("source_id")),id(j.at("source_instance")),execution::uint64(j.at("generation")),
    execution::uint64(j.at("first_seq")),execution::uint64(j.at("last_seq")),parse_time(j.at("source_timestamp")),
    parse_time(j.at("first_timestamp")),parse_time(j.at("last_timestamp")),execution::uint64(j.at("max_gap_ns")),boolean(j.at("complete"))};
  if(d.first_seq>d.last_seq||!contains(d.source_timestamp,d.first_timestamp)||!contains(d.source_timestamp,d.last_timestamp)||
     lower(d.first_timestamp)>lower(d.last_timestamp)||upper(d.first_timestamp)>upper(d.last_timestamp))
    throw std::invalid_argument("source coverage");
  if(d.first_seq==d.last_seq && (encode_time(d.first_timestamp)!=encode_time(d.last_timestamp)||d.max_gap_ns!=0))
    throw std::invalid_argument("single observation coverage");
  if(d.last_seq>d.first_seq) {
    const uint64_t count=d.last_seq-d.first_seq;
    const uint64_t distance=count==1?upper(d.last_timestamp)-lower(d.first_timestamp):
      (lower(d.last_timestamp)>upper(d.first_timestamp)?lower(d.last_timestamp)-upper(d.first_timestamp):0);
    const uint64_t minimum=distance/count+(distance%count!=0);
    if(d.max_gap_ns<minimum)throw std::invalid_argument("impossible gap summary");
  }
  return d;
}
inline Json encode_basis(const Basis& b) {
  Json deps=Json::array();for(const auto& d:b.dependencies)deps.push_back(encode_dependency(d));
  return {{"schema","nav-source/1"},{"source_id",b.source_id},{"source_instance",b.source_instance},
    {"generation",std::to_string(b.generation)},{"seq",std::to_string(b.seq)},{"boot_id",b.boot_id},
    {"simulated",b.simulated},{"valid",b.valid},{"reason",b.reason},{"config_revision",b.config_revision},
    {"reset_ref",b.reset_ref?encode_reset_ref(*b.reset_ref):Json(nullptr)},
    {"source_timestamp",b.source_timestamp?encode_time(*b.source_timestamp):Json(nullptr)},{"dependencies",deps}};
}
inline Basis parse_basis(const Json& j) {
  fields(j,{"schema","source_id","source_instance","generation","seq","boot_id","simulated","valid","reason","config_revision","reset_ref","source_timestamp","dependencies"});
  if(j.at("schema")!="nav-source/1"||!j.at("reason").is_string()||j.at("reason").get_ref<const std::string&>().size()>256)
    throw std::invalid_argument("source schema/reason");
  Basis b;b.source_id=id(j.at("source_id"));b.source_instance=id(j.at("source_instance"));b.boot_id=id(j.at("boot_id"));
  b.config_revision=id(j.at("config_revision"));b.reason=j.at("reason");b.generation=execution::uint64(j.at("generation"));
  b.seq=execution::uint64(j.at("seq"));b.simulated=boolean(j.at("simulated"));b.valid=boolean(j.at("valid"));
  if(!j.at("reset_ref").is_null())b.reset_ref=parse_reset_ref(j.at("reset_ref"));
  if(!j.at("source_timestamp").is_null())b.source_timestamp=parse_time(j.at("source_timestamp"));
  const auto& deps=j.at("dependencies");if(!deps.is_array()||deps.size()>32)throw std::invalid_argument("source capacity");
  for(const auto& d:deps)b.dependencies.push_back(parse_dependency(d));
  if(b.valid&&!b.source_timestamp)throw std::invalid_argument("missing valid source time");
  if(b.source_timestamp && b.source_timestamp->clock_domain!=b.boot_id)throw std::invalid_argument("source boot domain");
  for(const auto& d:b.dependencies) {
    if(d.source_timestamp.clock_domain!=b.boot_id|| (b.valid&&(!d.complete||!contains(*b.source_timestamp,d.source_timestamp))))
      throw std::invalid_argument("source dependency envelope");
  }
  return b;
}
inline std::optional<Dependency> summarize(const std::string& role,const std::string& source,const std::string& instance,
    uint64_t generation,uint64_t first_seq,const std::vector<SourceTime>& samples) {
  if(samples.empty()||samples.size()-1>UINT64_MAX-first_seq)return {};
  auto envelope=cover(samples,samples.front().clock_domain);if(!envelope)return {};
  uint64_t gap=0;
  for(size_t i=1;i<samples.size();++i) {
    if(lower(samples[i])<lower(samples[i-1])||upper(samples[i])<upper(samples[i-1]))return {};
    gap=std::max(gap,upper(samples[i])-lower(samples[i-1]));
  }
  return Dependency{role,source,instance,generation,first_seq,first_seq+samples.size()-1,*envelope,samples.front(),samples.back(),gap,true};
}
inline std::optional<Dependency> merge_contiguous(const Dependency& a,const Dependency& b) {
  if(a.role!=b.role||a.source_id!=b.source_id||a.source_instance!=b.source_instance||a.generation!=b.generation||
     !a.complete||!b.complete||a.last_seq==UINT64_MAX||b.first_seq!=a.last_seq+1)return {};
  auto envelope=cover({a.source_timestamp,b.source_timestamp},a.source_timestamp.clock_domain);
  if(!envelope||lower(b.first_timestamp)<lower(a.last_timestamp)||upper(b.first_timestamp)<upper(a.last_timestamp))return {};
  auto out=a;out.last_seq=b.last_seq;out.last_timestamp=b.last_timestamp;out.source_timestamp=*envelope;
  out.max_gap_ns=std::max({a.max_gap_ns,b.max_gap_ns,upper(b.first_timestamp)-lower(a.last_timestamp)});return out;
}
struct RolePolicy {uint64_t max_age_ns=0,max_gap_ns=0;};
struct SourcePolicy {
  std::string boot_id;bool simulated=false;
  std::map<std::string,std::string> bindings;
  std::map<std::string,RolePolicy> roles;
  std::optional<ResetRef> reset_ref;
};
inline std::optional<uint64_t> valid_until(const Basis& b,const SourcePolicy& p) {
  try {
    // In-memory callers get exactly the same structural checks as wire callers.
    parse_basis(encode_basis(b));
    auto bound=[&](const std::string& key,const std::string& instance) {
      auto it=p.bindings.find(key);return it!=p.bindings.end()&&it->second==instance;
    };
    if(!b.valid||b.boot_id!=p.boot_id||b.simulated!=p.simulated||!bound(b.source_id,b.source_instance)||p.roles.empty())return {};
    if(p.reset_ref&&(!b.reset_ref||!same_reset(*p.reset_ref,*b.reset_ref)))return {};
    uint64_t deadline=UINT64_MAX;std::set<std::string> seen;
    for(const auto& d:b.dependencies) {
      auto it=p.roles.find(d.role);
      if(it==p.roles.end()||!d.complete||!bound(d.source_id,d.source_instance)||d.max_gap_ns>it->second.max_gap_ns)return {};
      auto lo=lower(d.source_timestamp);if(it->second.max_age_ns>UINT64_MAX-lo)return {};
      deadline=std::min(deadline,lo+it->second.max_age_ns);seen.insert(d.role);
    }
    // Separate summaries do not remove the temporal gap between their endpoints.
    // Check a conservative bridge even if the producer could not merge them.
    for(const auto& a:b.dependencies)for(const auto& d:b.dependencies) {
      if(a.role!=d.role||a.source_id!=d.source_id||a.source_instance!=d.source_instance||a.generation!=d.generation||a.last_seq>=d.first_seq)continue;
      bool between=false;for(const auto& middle:b.dependencies) {
        if(middle.role==a.role&&middle.source_id==a.source_id&&middle.source_instance==a.source_instance&&middle.generation==a.generation&&
            middle.first_seq>a.last_seq&&middle.last_seq<d.first_seq){between=true;break;}
      }
      if(between)continue;
      if(lower(d.first_timestamp)<lower(a.last_timestamp)||upper(d.first_timestamp)<upper(a.last_timestamp)||
          upper(d.first_timestamp)-lower(a.last_timestamp)>p.roles.at(a.role).max_gap_ns)return {};
    }
    if(seen.size()!=p.roles.size())return {};return deadline;
  } catch(const std::exception&){return {};}
}
inline bool valid_at(const Basis& b,const SourcePolicy& p,uint64_t now_ns) {
  auto deadline=valid_until(b,p);
  return deadline&&now_ns<*deadline&&upper(*b.source_timestamp)<=now_ns;
}
enum class ObservationDecision {accepted,duplicate,rejected,invalidate};
class SourceTracker {
 public:
  SourceTracker(std::string source,std::string instance):source_(std::move(source)),instance_(std::move(instance)){}
  void bind(std::string source,std::string instance) {
    source_=std::move(source);instance_=std::move(instance);seen_=false;usable_=false;poisoned_=false;
  }
  bool usable() const {return usable_;}
  ObservationDecision observe(const Basis& b,const std::string& payload_identity) {
    if(b.source_id!=source_||b.source_instance!=instance_) {usable_=false;poisoned_=true;return ObservationDecision::invalidate;}
    if(seen_&&b.seq<seq_)return ObservationDecision::rejected;
    const auto identity=encode_basis(b).dump()+"\n"+payload_identity;
    if(seen_&&b.seq==seq_) {
      if(identity==identity_&&!poisoned_)return ObservationDecision::duplicate;
      usable_=false;poisoned_=true;return ObservationDecision::invalidate;
    }
    const bool generation_ok=!seen_||b.generation>=generation_;
    const bool gap=seen_&&seq_!=UINT64_MAX&&b.seq>seq_+1;
    seq_=b.seq;seen_=true;identity_=identity;
    if(!generation_ok||poisoned_) {usable_=false;return ObservationDecision::invalidate;}
    generation_=b.generation;
    if(gap){usable_=false;return ObservationDecision::invalidate;}
    try {parse_basis(encode_basis(b));usable_=b.valid;}catch(const std::exception&){usable_=false;}
    return usable_?ObservationDecision::accepted:ObservationDecision::invalidate;
  }
 private:
  std::string source_,instance_,identity_;uint64_t seq_=0,generation_=0;bool seen_=false,usable_=false,poisoned_=false;
};
struct ClockMapping {
  std::string input_domain,output_domain;
  int64_t offset_ns=0;uint64_t uncertainty_ns=0,valid_lower_ns=0,valid_upper_ns=0;bool verified=false;
};
// Exact binary64 mantissa * 1e9, with integer outward rounding, not double-to-u64.
inline std::optional<uint64_t> seconds_ns(double s,bool round_up) {
  if(!std::isfinite(s)||s<0)return {};
  uint64_t bits;std::memcpy(&bits,&s,sizeof(bits));
  const unsigned exp=unsigned((bits>>52)&2047);uint64_t mantissa=bits&((uint64_t(1)<<52)-1);
  int shift=exp?int(exp)-1023-52:-1074;if(exp)mantissa|=uint64_t(1)<<52;
  unsigned __int128 n=static_cast<unsigned __int128>(mantissa)*1000000000;
  if(shift>=0) {
    if(shift>=64||n>(static_cast<unsigned __int128>(UINT64_MAX)>>shift))return {};
    return uint64_t(n<<shift);
  }
  const unsigned right=unsigned(-shift);
  if(right>=128)return n&&round_up?1:0;
  const auto mask=(static_cast<unsigned __int128>(1)<<right)-1;
  auto result=(n>>right)+(round_up&&(n&mask)?1:0);
  if(result>UINT64_MAX)return {};return uint64_t(result);
}
inline std::optional<SourceTime> mapped_seconds_interval(double seconds,const ClockMapping& mapping,std::optional<uint64_t> delay) {
  if(!mapping.verified||!delay||mapping.input_domain.empty()||mapping.output_domain.empty())return {};
  auto lo=seconds_ns(std::nextafter(seconds,-INFINITY),false),hi=seconds_ns(std::nextafter(seconds,INFINITY),true);
  if(!lo||!hi||*lo<mapping.valid_lower_ns||*hi>mapping.valid_upper_ns)return {};
  __int128 low=static_cast<__int128>(*lo)+mapping.offset_ns-mapping.uncertainty_ns-*delay;
  __int128 high=static_cast<__int128>(*hi)+mapping.offset_ns+mapping.uncertainty_ns;
  if(low<0||high>UINT64_MAX)return {};return interval(uint64_t(low),uint64_t(high),mapping.output_domain);
}
}
