#pragma once
#include "source_derive.hpp"
#include "source_packet.hpp"
namespace dora_nav::source {
inline Basis in_role(Basis basis,const std::string& prefix) {
  for(auto& d:basis.dependencies)d.role=prefix+"."+d.role;return basis;
}
inline SourcePolicy select_roles(SourcePolicy policy,std::initializer_list<std::string> prefixes) {
  for(auto it=policy.roles.begin();it!=policy.roles.end();) {
    bool keep=false;for(const auto& prefix:prefixes)if(it->first.rfind(prefix+".",0)==0)keep=true;
    if(!keep)it=policy.roles.erase(it);else ++it;
  }
  return policy;
}
class SourceInputs {
 public:
  explicit SourceInputs(SourcePolicy policy):policy_(std::move(policy)){}
  ObservationDecision observe(const std::string& slot,std::optional<Basis> basis,const std::string& payload) {
    auto reject=[&]{values_.erase(slot);return ObservationDecision::invalidate;};
    if(!basis)return reject();
    auto it=trackers_.find(slot);
    if(it==trackers_.end()) {
      auto binding=policy_.bindings.find(basis->source_id);if(binding==policy_.bindings.end())return reject();
      it=trackers_.try_emplace(slot,basis->source_id,binding->second).first;
    }
    auto decision=it->second.observe(*basis,payload);
    if(decision==ObservationDecision::duplicate)return decision;
    if(decision!=ObservationDecision::accepted||basis->boot_id!=policy_.boot_id||basis->simulated!=policy_.simulated)return reject();
    try{parse_basis(encode_basis(*basis));}catch(const std::exception&){return reject();}
    values_[slot]=*basis;return decision;
  }
  std::optional<Basis> get(const std::string& slot) const {auto it=values_.find(slot);return it==values_.end()?std::optional<Basis>{}:it->second;}
  void reject(const std::string& slot,std::string_view packet) {
    values_.erase(slot);
    try {
      auto metadata=packet;
      if(packet.substr(0,8)=="DNAVSRC1") {
        const auto n=read_u32(packet,8);if(packet.size()<12||n>65536||n>packet.size()-12)throw std::invalid_argument("source metadata");
        metadata=packet.substr(12,n);
      }
      const auto value=parse_json_strict(metadata).at("basis");
      // Time/geometry may be broken, but a strictly typed identity still advances
      // the stream high-water mark. Never recover it via floating point.
      Basis b;b.source_id=id(value.at("source_id"));b.source_instance=id(value.at("source_instance"));
      b.seq=execution::uint64(value.at("seq"));b.generation=execution::uint64(value.at("generation"));
      b.boot_id=id(value.at("boot_id"));b.simulated=boolean(value.at("simulated"));b.config_revision=id(value.at("config_revision"));
      b.valid=false;b.reason="malformed_packet";observe(slot,b,std::string(packet));
    }catch(const std::exception&){}
  }
  void clear(){values_.clear();}
  void clear(const std::string& slot){values_.erase(slot);}
 private:
  SourcePolicy policy_;std::map<std::string,SourceTracker> trackers_;std::map<std::string,Basis> values_;
};
inline bool accept_reset(std::optional<ResetRef>& current,const ResetRef& next,const SourcePolicy& policy) {
  parse_reset_ref(encode_reset_ref(next));auto bound=policy.bindings.find(next.source_id);
  if(bound==policy.bindings.end()||bound->second!=next.source_instance)throw std::invalid_argument("reset binding");
  if(current) {
    if(current->source_id!=next.source_id||current->source_instance!=next.source_instance||next.seq<current->seq)throw std::invalid_argument("reset order");
    if(same_reset(*current,next))return false;
  }
  current=next;return true;
}
}
