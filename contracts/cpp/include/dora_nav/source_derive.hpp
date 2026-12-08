#pragma once
#include "source_context.hpp"
namespace dora_nav::source {
inline Basis derive_basis(const SourceConfig& c,uint64_t seq,uint64_t generation,
    const std::vector<Basis>& inputs,const SourcePolicy& policy,std::optional<ResetRef> reset={}) {
  auto out=invalid_basis(c,seq,"missing_dependencies");out.generation=generation;out.reset_ref=reset;
  try {
    if(inputs.empty())return out;
    std::vector<SourceTime> times;
    for(const auto& b:inputs) {
      parse_basis(encode_basis(b));
      auto binding=policy.bindings.find(b.source_id);
      if(!b.valid||b.boot_id!=c.boot_id||b.simulated!=c.simulated||binding==policy.bindings.end()||binding->second!=b.source_instance)return out;
      times.push_back(*b.source_timestamp);
      for(const auto& dep:b.dependencies) {
        bool found=false;
        for(auto& prior:out.dependencies) {
          if(encode_dependency(prior)==encode_dependency(dep)){found=true;break;}
          if(auto combined=merge_contiguous(prior,dep)){prior=*combined;found=true;break;}
        }
        if(!found)out.dependencies.push_back(dep);
        if(out.dependencies.size()>32)return invalid_basis(c,seq,"dependency_capacity");
      }
    }
    // A merged dependency envelope can sit a few ns below its inputs (odd-width intervals round down 1 ns per merge);
    // the basis must still contain every dependency it reports.
    for(const auto& dep:out.dependencies)times.push_back(dep.source_timestamp);
    out.source_timestamp=cover(times,c.boot_id);out.valid=bool(out.source_timestamp);out.reason=out.valid?"":"mixed_clock";
    if(!valid_until(out,policy)){out.valid=false;out.reason="dependency_policy";}
  } catch(const std::exception&){out.valid=false;out.reason="malformed_dependencies";}
  return out;
}
inline bool finite_pose(const Json& value) {
  try {
    const auto& p=value.at("pose").at("position");const auto& q=value.at("pose").at("orientation");
    for(auto k:{"x","y","z"})if(!p.at(k).is_number()||!std::isfinite(p.at(k).get<double>()))return false;
    double norm=0;
    for(auto k:{"x","y","z","w"}){if(!q.at(k).is_number())return false;double v=q.at(k);if(!std::isfinite(v))return false;norm+=v*v;}
    return std::abs(norm-1)<1e-5;
  }catch(const std::exception&){return false;}
}
}
