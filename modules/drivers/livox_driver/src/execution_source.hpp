#pragma once
// Livox Mid-360 /2 source (nav-source/1, contracts/source_basis.md): one bound node, two leaf streams. The lidar is the
// manifest's first source ID (pointcloud + pointcloud_execution), its built-in IMU the second (imu with basis +
// imu_execution). Times are the host CLOCK_MONOTONIC at packet receipt, widened by the declared sample delay bound;
// the lidar's own or a wall-clock stamp is never used. Nothing received before activation is published. SDK-independent,
// so it is tested offline: tests/runtime_v2/test_livox_source.cpp.
#include <dora_nav/source_config.hpp>
#include <dora_nav/source_packet.hpp>
#include "receipt_span.hpp"
#include <array>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>
#include <vector>
namespace livox_dora {
using dora_nav::source::Basis;using dora_nav::source::Json;using dora_nav::source::SourceConfig;using dora_nav::source::SourceTime;

// The only input clock this driver stamps; its mapping to the boot's CLOCK_MONOTONIC is the identity.
inline constexpr const char* kReceiptDomain="mono";

// Acquisition interval of data received in [first, last]: the declared sample delay bound (acquisition to receipt)
// and the mapping uncertainty widen it. Unknown receipts or delay, or a mapping that is not the verified identity on
// this boot's monotonic clock, leave it unknown: the observation is then invalid.
inline std::optional<SourceTime> receipt_interval(const ReceiptSpan& r,const SourceConfig& c) {
  const auto& m=c.mapping;
  if(!r.known||!c.sample_delay_bound_ns||!m.verified||m.input_domain!=kReceiptDomain||m.output_domain!=c.boot_id||
     m.offset_ns!=0||r.first_ns>r.last_ns||r.first_ns<m.valid_lower_ns||r.last_ns>m.valid_upper_ns)return {};
  const unsigned __int128 below=static_cast<unsigned __int128>(*c.sample_delay_bound_ns)+m.uncertainty_ns;
  if(below>r.first_ns||r.last_ns>UINT64_MAX-m.uncertainty_ns)return {};
  return dora_nav::source::interval(r.first_ns-uint64_t(below),r.last_ns+m.uncertainty_ns,c.boot_id);
}

// One IMU sample as the Mid-360 reports it: gyro in rad/s, acceleration in g.
struct ImuReading {std::array<double,3> gyro{},accel_g{};double algorithm_time_s=0;};

// The legacy imu output, unchanged by /2: acceleration stays in g (the profile's sensors.lidar.imu_accel_unit, default
// g, tells HDL), header.timestamp keeps its algorithm meaning (the SDK's packet time, seconds).
inline Json imu_json(const ImuReading& r,const std::string& frame) {
  Json j;
  j["header"]["frame_id"]=frame;j["header"]["timestamp"]=r.algorithm_time_s;
  j["angular_velocity"]["x"]=r.gyro[0];j["angular_velocity"]["y"]=r.gyro[1];j["angular_velocity"]["z"]=r.gyro[2];
  j["linear_acceleration"]["x"]=r.accel_g[0];j["linear_acceleration"]["y"]=r.accel_g[1];j["linear_acceleration"]["z"]=r.accel_g[2];
  return j;
}

struct Output {std::string port;std::vector<char> data;};

// Poll threads push; only the Dora context owner (main) sends. Overflow drops the oldest: the stream's sequence and
// sample intervals keep the loss visible, nothing is restamped.
class ExecutionOutbox {
 public:
  explicit ExecutionOutbox(size_t capacity):capacity_(capacity) {if(!capacity)throw std::invalid_argument("zero outbox capacity");}
  bool push(Output output) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(stopped_||output.data.size()>64*1024*1024)return false;
    if(queue_.size()==capacity_)queue_.pop_front();
    queue_.push_back(std::move(output));return true;
  }
  template<class Send>void flush(Send send) {
    std::deque<Output> outputs;
    {std::lock_guard<std::mutex> lock(mutex_);if(stopped_)return;outputs.swap(queue_);}
    for(const auto& output:outputs)send(output);
  }
  void stop() {std::lock_guard<std::mutex> lock(mutex_);stopped_=true;queue_.clear();}
 private:
  size_t capacity_;std::mutex mutex_;std::deque<Output> queue_;bool stopped_=false;
};

class SourceStreams {
 public:
  // lidar: the bound node's leaf config (its source_id is the manifest's first); source_ids: the node's manifest
  // entry, exactly the lidar then its IMU. The IMU stream is the same config under the second ID.
  SourceStreams(const SourceConfig& lidar,const std::vector<std::string>& source_ids):lidar_(lidar),imu_(lidar) {
    if(source_ids.size()!=2||source_ids[0]!=lidar.source_id||source_ids[1]==source_ids[0])
      throw std::invalid_argument("a lidar with a built-in IMU is bound as its lidar source, then its IMU source");
    imu_.source_id=dora_nav::source::id(source_ids[1]);
  }
  SourceStreams(const SourceStreams&)=delete;SourceStreams& operator=(const SourceStreams&)=delete;
  // Once, when the binding is active. Data received earlier, or that cannot be placed after it, is dropped.
  void activate(uint64_t now_ns) {
    std::lock_guard<std::mutex> lock(mutex_);if(active_)throw std::logic_error("source streams activated twice");
    active_=true;activation_ns_=now_ns;
  }
  // pointcloud (the legacy bytes) and pointcloud_execution (the same bytes in the DNAVSRC1 envelope), or nothing.
  std::vector<Output> cloud(const ReceiptSpan& receipt,const std::string& raw_format,const std::vector<char>& raw) {
    uint64_t seq=0;if(!admit(receipt,cloud_seq_,seq))return {};
    const auto basis=dora_nav::source::leaf_basis(lidar_,seq,"scan",receipt_interval(receipt,lidar_),"unverified_scan_receipt");
    return {{"pointcloud",raw},{"pointcloud_execution",dora_nav::source::wrap_cloud(raw_format,lidar_.frame,basis,{raw.data(),raw.size()})}};
  }
  // imu (the legacy JSON with basis) and imu_execution (WIT's sensor.execution_imu/v1 fields): one observation, or nothing.
  std::vector<Output> imu(const ImuReading& r,uint64_t receipt_ns) {
    ReceiptSpan receipt;receipt.add(receipt_ns);
    uint64_t seq=0;if(!admit(receipt,imu_seq_,seq))return {};
    auto b=dora_nav::source::leaf_basis(imu_,seq,"imu",receipt_interval(receipt,imu_),"unverified_sample_interval");
    for(const auto* axes:{&r.gyro,&r.accel_g})for(auto v:*axes)if(!std::isfinite(v))b=dora_nav::source::invalid_basis(imu_,seq,"nonfinite_imu");
    auto legacy=imu_json(r,imu_.frame);dora_nav::source::attach_basis(legacy,b);
    const Json execution={{"source_id",b.source_id},{"source_instance",b.source_instance},{"seq",std::to_string(seq)},
      {"source_timestamp",b.source_timestamp?dora_nav::source::encode_time(*b.source_timestamp):Json(nullptr)},
      {"simulated",b.simulated},{"valid",b.valid},{"frame",imu_.frame},{"angular_velocity_unit","rad/s"},
      {"angular_velocity",{{"x",r.gyro[0]},{"y",r.gyro[1]},{"z",r.gyro[2]}}}};
    return {{"imu",bytes(legacy.dump())},{"imu_execution",bytes(execution.dump())}};
  }
 private:
  bool admit(const ReceiptSpan& receipt,uint64_t& stream_seq,uint64_t& seq) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!active_||!receipt.known||receipt.first_ns<activation_ns_)return false;
    if(stream_seq==UINT64_MAX)throw std::overflow_error("livox source sequence exhausted");
    seq=++stream_seq;return true;
  }
  static std::vector<char> bytes(const std::string& s) {return {s.begin(),s.end()};}
  SourceConfig lidar_,imu_;std::mutex mutex_;bool active_=false;uint64_t activation_ns_=0,cloud_seq_=0,imu_seq_=0;
};
}
