#pragma once
#include <dora_nav/source_config.hpp>
#include "wit_hwt9073.h"
namespace wit {
struct PollTiming {
  uint64_t mono_before_ns=0,mono_after_ns=0,realtime_receipt_ns=0;
  std::string mapping_id;
  uint64_t realtime_before_ns=0;
};
using dora_nav::source::SourceConfig;
using dora_nav::source::Json;
dora_nav::source::Basis makeBasis(const PollTiming&,const SourceConfig&,uint64_t);
Json makeExecutionSample(const ImuSample&,const PollTiming&,const SourceConfig&,uint64_t);
Json imuWithBasis(const ImuSample&,const PollTiming&,const SourceConfig&,uint64_t);
}
