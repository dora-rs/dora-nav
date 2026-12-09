#pragma once
// Livox Mid-360 /2 source (nav-source/1, contracts/source_basis.md): one bound node, two leaf streams. The lidar is the
// manifest's first source ID (pointcloud + pointcloud_execution), its built-in IMU the second (imu with basis +
// imu_execution). Times are the host CLOCK_MONOTONIC at packet receipt, widened by the declared sample delay bound;
// the lidar's own or a wall-clock stamp is never a basis time. The legacy timestamps the estimators compute with keep
// that clock, so a step in it (against receipt, beyond the delay and clock-step bounds, confirmed by the next
// observation) invalidates the stream until a graph restart. Nothing received before activation is published. SDK-independent, so it is tested offline:
// tests/runtime_v2/test_livox_source.cpp.
#include <dora_nav/source_config.hpp>
#include <dora_nav/source_packet.hpp>
#include "receipt_span.hpp"
#include <array>
#include <cmath>
#include <deque>
#include <iostream>
#include <mutex>
#include <optional>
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

// One IMU sample as the Mid-360 reports it: gyro in rad/s, acceleration in g; algorithm_ns is the SDK's packet time.
struct ImuReading {std::array<double,3> gyro{},accel_g{};uint64_t algorithm_ns=0;};

// The legacy imu output, unchanged by /2: acceleration stays in g (the profile's sensors.lidar.imu_accel_unit, default
// g, tells HDL), header.timestamp keeps its algorithm meaning (the SDK's packet time, seconds).
inline Json imu_json(const ImuReading& r,const std::string& frame) {
  Json j;
  j["header"]["frame_id"]=frame;j["header"]["timestamp"]=r.algorithm_ns/1e9;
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

// Before the binding handshake (nothing is replied yet): the bound node is exactly this lidar and its IMU, its config
// parses as a leaf config (as it will after activation) and labels data with the driver's own frame.
// binding: NAV_SOURCE_BINDING ({manifest, node_id}); config: NAV_SOURCE_CONFIG. Throws std::exception.
inline void check_source_files(const Json& binding,const Json& config,const std::string& driver_frame) {
  dora_nav::source::source_config_from_json(config,"preflight","preflight");
  const auto& ids=binding.at("manifest").at("nodes").at(binding.at("node_id").get<std::string>()).at("source_ids");
  if(!ids.is_array()||ids.size()!=2||ids[0]!=config.at("source_id")||ids[1]==ids[0])
    throw std::invalid_argument("a lidar with a built-in IMU is bound as its lidar source, then its IMU source");
  if(config.at("frame")!=driver_frame)
    throw std::invalid_argument("source frame "+config.at("frame").dump()+" is not the driver's frame "+driver_frame);
}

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
    uint64_t seq=0;bool steady=false;if(!admit(receipt,cloud_,seq,steady))return {};
    auto basis=dora_nav::source::leaf_basis(lidar_,seq,"scan",receipt_interval(receipt,lidar_),"unverified_scan_receipt");
    if(!steady)basis=dora_nav::source::invalid_basis(lidar_,seq,"algorithm_clock_step");
    return {{"pointcloud",raw},{"pointcloud_execution",dora_nav::source::wrap_cloud(raw_format,lidar_.frame,basis,{raw.data(),raw.size()})}};
  }
  // imu (the legacy JSON with basis) and imu_execution (WIT's sensor.execution_imu/v1 fields): one observation, or nothing.
  std::vector<Output> imu(const ImuReading& r,uint64_t receipt_ns) {
    ReceiptSpan receipt;receipt.add(receipt_ns,r.algorithm_ns);
    uint64_t seq=0;bool steady=false;if(!admit(receipt,imu_stream_,seq,steady))return {};
    auto b=dora_nav::source::leaf_basis(imu_,seq,"imu",receipt_interval(receipt,imu_),"unverified_sample_interval");
    if(!steady)b=dora_nav::source::invalid_basis(imu_,seq,"algorithm_clock_step");
    for(const auto* axes:{&r.gyro,&r.accel_g})for(auto v:*axes)if(!std::isfinite(v))b=dora_nav::source::invalid_basis(imu_,seq,"nonfinite_imu");
    auto legacy=imu_json(r,imu_.frame);dora_nav::source::attach_basis(legacy,b);
    const Json execution={{"source_id",b.source_id},{"source_instance",b.source_instance},{"seq",std::to_string(seq)},
      {"source_timestamp",b.source_timestamp?dora_nav::source::encode_time(*b.source_timestamp):Json(nullptr)},
      {"simulated",b.simulated},{"valid",b.valid},{"frame",imu_.frame},{"angular_velocity_unit","rad/s"},
      {"angular_velocity",{{"x",r.gyro[0]},{"y",r.gyro[1]},{"z",r.gyro[2]}}}};
    return {{"imu",bytes(legacy.dump())},{"imu_execution",bytes(execution.dump())}};
  }
 private:
  struct Stream {const char* name;uint64_t seq=0;std::optional<int64_t> offset_ns,off_ns;bool after_off=false,stepped=false;};
  // Admits data received after activation and numbers it. steady: its algorithm clock held against receipt across the
  // observation and against the stream's last steady one (which follows slow drift), within the sample delay bound
  // (with PTP the algorithm time is the sample time, received up to that much later) plus clock_step_bound_ns. One
  // observation off is unsteady by itself (a late delivery, a preemption between the two clock reads); so is a burst
  // after a receive stall, whose late samples each stand a sample period from the one before. A second in a row at
  // the same offset is a step, and the stream stays unsteady: an estimator would otherwise integrate across the jump.
  // The first observation back on the reference after an off one is not steady either: it may be a stepped sample
  // whose lateness happens to cancel the step.
  // The stream's first observation sets its reference; if that one was itself off, the stream latches at start.
  bool admit(const ReceiptSpan& receipt,Stream& stream,uint64_t& seq,bool& steady) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!active_||!receipt.known||receipt.first_ns<activation_ns_)return false;
    if(stream.seq==UINT64_MAX)throw std::overflow_error("livox source sequence exhausted");
    seq=++stream.seq;
    const __int128 bound=static_cast<__int128>(lidar_.sample_delay_bound_ns.value_or(0))+lidar_.clock_step_bound_ns;
    const auto near=[&](int64_t a,int64_t b) {const __int128 d=static_cast<__int128>(a)-b;return -bound<=d&&d<=bound;};
    const auto at=[&](int64_t ref) {return near(receipt.offset_lo_ns,ref)&&near(receipt.offset_hi_ns,ref);};
    const bool sound=!receipt.offset_overflow&&near(receipt.offset_hi_ns,receipt.offset_lo_ns);
    const bool on=sound&&(!stream.offset_ns||at(*stream.offset_ns));
    steady=on&&!stream.stepped&&!stream.after_off;
    if(stream.stepped)return true;
    stream.after_off=!on;
    if(on) {stream.offset_ns=receipt.offset_hi_ns;stream.off_ns.reset();}
    else if(sound&&stream.off_ns&&at(*stream.off_ns)) {
      stream.stepped=true;
      std::cerr<<"livox /2: the "<<stream.name<<" stream's algorithm clock stepped against host receipt; its "
                 "observations stay invalid until a graph restart"<<std::endl;
    }else if(sound)stream.off_ns=receipt.offset_hi_ns;
    else stream.off_ns.reset();
    return true;
  }
  static std::vector<char> bytes(const std::string& s) {return {s.begin(),s.end()};}
  SourceConfig lidar_,imu_;std::mutex mutex_;bool active_=false;uint64_t activation_ns_=0;Stream cloud_{"cloud"},imu_stream_{"imu"};
};
}
