#include "measurement_basis.h"
namespace LI2Sup {
using namespace dora_nav::source;
MeasurementBasisState::MeasurementBasisState(SourceConfig c,SourcePolicy p):config_(std::move(c)),policy_(std::move(p)) {
  policy_.bindings[config_.source_id]=config_.source_instance;
  policy_.bindings[config_.source_id+".prediction"]=config_.source_instance;
}
Basis MeasurementBasisState::combine(const std::vector<std::optional<Basis>>& inputs,bool prediction) {
  auto c=config_;if(prediction)c.source_id+=".prediction";
  auto& sequence=prediction?prediction_seq_:group_seq_;
  if(sequence==UINT64_MAX)throw std::overflow_error("LIO provenance sequence exhausted");
  auto out=invalid_basis(c,++sequence,"incomplete_consumption");out.generation=generation_;
  try {
    if(inputs.empty())return out;
    std::vector<Dependency> deps;std::vector<SourceTime> times;
    for(const auto& input:inputs) {
      if(!input||!input->valid)return out;
      const auto& b=*input;parse_basis(encode_basis(b));
      auto bound=policy_.bindings.find(b.source_id);
      if(bound==policy_.bindings.end()||bound->second!=b.source_instance||b.boot_id!=config_.boot_id||b.simulated!=config_.simulated)return out;
      times.push_back(*b.source_timestamp);
      for(const auto& d:b.dependencies) {
        bool added=false;
        for(auto& prior:deps) {
          if(encode_dependency(prior)==encode_dependency(d)) {added=true;break;}
          if(auto merged=merge_contiguous(prior,d)){prior=*merged;added=true;break;}
          // Partial overlaps remain separate; no payload proof is invented.
          if(prior.role==d.role&&prior.source_id==d.source_id&&prior.source_instance==d.source_instance&&
              prior.generation==d.generation&&prior.last_seq<d.first_seq&&d.first_seq-prior.last_seq>1)return out;
        }
        if(!added)deps.push_back(d);
        if(deps.size()>32)return out;
      }
    }
    // Merged envelopes can sit a few ns below the inputs (odd-width rounding per merge); cover them too.
    for(const auto& d:deps)times.push_back(d.source_timestamp);
    out.source_timestamp=cover(times,config_.boot_id);if(!out.source_timestamp)return out;
    out.dependencies=std::move(deps);out.valid=true;out.reason="";
    if(!valid_until(out,policy_)){out.valid=false;out.reason="consumption_policy";}
    return out;
  } catch(const std::exception&){out.valid=false;out.reason="malformed_consumption";return out;}
}
Basis MeasurementBasisState::selectForGroup(const ConsumedMeasurementIds& ids) {
  std::vector<std::optional<Basis>> inputs;
  if(ids.previous_boundary)inputs.push_back(ids.previous_boundary);
  inputs.insert(inputs.end(),ids.imu.begin(),ids.imu.end());inputs.push_back(ids.lidar);
  return combine(inputs,false);
}
void MeasurementBasisState::acceptUpdate(const Basis& basis) {
  prediction_=basis;prediction_invalid_=!basis.valid;
}
Basis MeasurementBasisState::recordPrediction(const ConsumedMeasurementIds& ids) {
  std::vector<std::optional<Basis>> inputs={prediction_,ids.previous_boundary};
  inputs.insert(inputs.end(),ids.imu.begin(),ids.imu.end());
  auto b=combine(inputs,true);
  if(prediction_invalid_||!b.valid){b.valid=false;b.reason="prediction_dependency_gap";prediction_invalid_=true;}
  prediction_=b;return b;
}
void MeasurementBasisState::invalidatePrediction(){prediction_invalid_=true;}
void MeasurementBasisState::reset() {
  if(generation_==UINT64_MAX)throw std::overflow_error("LIO generation exhausted");
  ++generation_;prediction_.reset();prediction_invalid_=true;
}
}
