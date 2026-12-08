#pragma once
#include "source_inputs.hpp"
#include "source_packet.hpp"
namespace dora_nav::source {
inline Basis parse_mirrored_source(const Json& value) {
  auto b=parse_basis(value.at("basis"));
  if(value.at("source_id")!=b.source_id||boolean(value.at("valid"))!=b.valid||boolean(value.at("simulated"))!=b.simulated||
     value.at("source_timestamp")!=(b.source_timestamp?encode_time(*b.source_timestamp):Json(nullptr)))
    throw std::invalid_argument("source mirrors");
  return b;
}
inline Basis parse_imu_source(const Json& value,const std::string& frame) {
  auto b=parse_mirrored_source(value);
  if(value.at("header").at("frame_id")!=frame)throw std::invalid_argument("IMU frame");
  const auto& stamp=value.at("header").at("timestamp");
  if(!stamp.is_number()||!std::isfinite(stamp.get<double>()))throw std::invalid_argument("IMU algorithm time");
  for(auto field:{"linear_acceleration","angular_velocity"})for(auto axis:{"x","y","z"}) {
    const auto& v=value.at(field).at(axis);if(!v.is_number()||!std::isfinite(v.get<double>()))throw std::invalid_argument("IMU vector");
  }
  return b;
}
inline OwnedCloudPacket parse_cloud_source(std::string_view wire,const std::string& format,const std::string& frame) {
  auto packet=unwrap_cloud(wire,64*1024*1024);
  if(packet.raw_format!=format||packet.frame!=frame)throw std::invalid_argument("cloud format/frame");
  return packet;
}
}
