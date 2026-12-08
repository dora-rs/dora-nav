#pragma once
#include <dora_nav/source_config.hpp>
#include <dora_nav/source_packet.hpp>
#include <memory>
namespace rslidar_dora {
using namespace dora_nav::source;
struct CaptureIdentity {
  SourceConfig config;uint64_t seq=0,capture_mono_ns=0;int src_type=0;
  bool use_lidar_clock=false,ts_first_point=false;std::string pcap_path;
};
struct ScanTimeRange {double first_seconds=0,last_seconds=0;bool known=false;};
template<class Cloud>struct CapturedCloud {std::shared_ptr<Cloud> msg;CaptureIdentity capture;};
template<class Cloud>CapturedCloud<Cloud> captureCloud(std::shared_ptr<Cloud> msg,CaptureIdentity capture) {
  return {std::move(msg),std::move(capture)};
}
template<class Points>ScanTimeRange scanTimeRange(const Points& points) {
  if(points.empty())return {};
  double lo=INFINITY,hi=-INFINITY;
  for(const auto& p:points) {if(!std::isfinite(p.timestamp)||p.timestamp<0)return {};lo=std::min(lo,p.timestamp);hi=std::max(hi,p.timestamp);}
  return {lo,hi,true};
}
inline Basis makeCloudBasis(const CaptureIdentity& capture,const ScanTimeRange& range,const SourceConfig& config) {
  auto c=config;c.simulated=c.simulated||capture.src_type==3;
  const auto domain=capture.src_type==3?"pcap":capture.use_lidar_clock?"device":"host-realtime";
  if(!range.known||range.first_seconds>range.last_seconds||c.mapping.input_domain!=domain||
     (capture.src_type!=1&&capture.src_type!=3)||capture.config.config_revision!=c.config_revision)
    return invalid_basis(c,capture.seq,"unknown_scan_clock");
  auto first=mapped_seconds_interval(range.first_seconds,c.mapping,c.sample_delay_bound_ns);
  auto last=mapped_seconds_interval(range.last_seconds,c.mapping,c.sample_delay_bound_ns);
  if(!first||!last)return invalid_basis(c,capture.seq,"unverified_scan_interval");
  return leaf_basis(c,capture.seq,"scan",cover({*first,*last},c.boot_id),"scan_interval");
}
}
