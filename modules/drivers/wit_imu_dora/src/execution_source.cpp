#include "execution_source.h"
namespace wit {
using namespace dora_nav::source;
Basis makeBasis(const PollTiming& t,const SourceConfig& c,uint64_t seq) {
  const __int128 wall=static_cast<__int128>(t.realtime_receipt_ns)-t.realtime_before_ns;
  const __int128 mono=static_cast<__int128>(t.mono_after_ns)-t.mono_before_ns;
  const auto difference=wall>mono?wall-mono:mono-wall;
  if(!c.sample_delay_bound_ns||t.mapping_id!=c.config_revision||mono<0||wall<0||difference>c.clock_step_bound_ns||
     *c.sample_delay_bound_ns>t.mono_before_ns)return invalid_basis(c,seq,"unverified_sample_interval");
  return leaf_basis(c,seq,"imu",interval(t.mono_before_ns-*c.sample_delay_bound_ns,t.mono_after_ns,c.boot_id),"sample_interval");
}
Json makeExecutionSample(const ImuSample& s,const PollTiming& timing,const SourceConfig& config,uint64_t seq) {
  auto b=makeBasis(timing,config,seq);
  for(auto v:s.gyr)if(!std::isfinite(v))b=invalid_basis(config,seq,"nonfinite_imu");
  for(auto v:s.acc)if(!std::isfinite(v))b=invalid_basis(config,seq,"nonfinite_imu");
  return {{"source_id",b.source_id},{"source_instance",b.source_instance},{"seq",std::to_string(seq)},
    {"source_timestamp",b.source_timestamp?encode_time(*b.source_timestamp):Json(nullptr)},
    {"simulated",b.simulated},{"valid",b.valid},{"frame",config.frame},{"angular_velocity_unit","rad/s"},
    {"angular_velocity",{{"x",s.gyr[0]},{"y",s.gyr[1]},{"z",s.gyr[2]}}}};
}
Json imuWithBasis(const ImuSample& s,const PollTiming& t,const SourceConfig& c,uint64_t seq) {
  auto j=Json::parse(imuToJson(s,seq,c.frame));auto b=makeBasis(t,c,seq);
  for(auto v:s.gyr)if(!std::isfinite(v))b=invalid_basis(c,seq,"nonfinite_imu");
  for(auto v:s.acc)if(!std::isfinite(v))b=invalid_basis(c,seq,"nonfinite_imu");
  attach_basis(j,b);return j;
}
}
