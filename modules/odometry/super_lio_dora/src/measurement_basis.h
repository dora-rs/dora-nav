#pragma once
#include <dora_nav/source_config.hpp>
namespace LI2Sup {
using dora_nav::source::Basis;
using dora_nav::source::SourceConfig;
using dora_nav::source::SourcePolicy;
// These are selected from the paired algorithm queues, never a second arrival FIFO.
struct ConsumedMeasurementIds {
  std::optional<Basis> lidar,previous_boundary;
  std::vector<std::optional<Basis>> imu;
};
class MeasurementBasisState {
 public:
  MeasurementBasisState(SourceConfig config,SourcePolicy policy);
  Basis selectForGroup(const ConsumedMeasurementIds&);
  Basis recordPrediction(const ConsumedMeasurementIds&);
  void acceptUpdate(const Basis&);
  void reset();
  void invalidatePrediction();
 private:
  Basis combine(const std::vector<std::optional<Basis>>&,bool prediction);
  SourceConfig config_;SourcePolicy policy_;
  uint64_t group_seq_=0,prediction_seq_=0,generation_=0;
  std::optional<Basis> prediction_;
  bool prediction_invalid_=true;
};
}
