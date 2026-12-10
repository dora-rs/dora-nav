#include "ourrosbag/msg_decoder.hpp"
#include "ourrosbag/binary_reader.hpp"

#include <chrono>
#include <cstring>
#include <stdexcept>

namespace ourrosbag {

namespace {

HeaderMsg readRos1Header(BinaryReader& r) {
  HeaderMsg h;
  h.seq = r.readU32();
  const uint32_t sec = r.readU32();
  const uint32_t nsec = r.readU32();
  h.stamp_sec = static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  h.frame_id = r.readRos1String();
  return h;
}

HeaderMsg readCdrHeader(BinaryReader& r, size_t origin) {
  HeaderMsg h;
  r.alignFrom(origin, 4);
  const int32_t sec = r.readI32();
  const uint32_t nsec = r.readU32();
  h.stamp_sec = static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  h.frame_id = r.readCdrString(origin);
  return h;
}

size_t beginCdr(BinaryReader& r) {
  if (r.remaining() < 4) {
    throw std::runtime_error("CDR payload too short for encapsulation header");
  }
  const uint8_t rep0 = r.readU8();
  const uint8_t rep1 = r.readU8();
  (void)r.readU16();  // options
  // 0x00, 0x01 = CDR_LE; 0x00, 0x03 = PL_CDR_LE
  if (rep0 != 0x00 || (rep1 != 0x01 && rep1 != 0x03)) {
    throw std::runtime_error("Unsupported CDR encapsulation (expected little-endian CDR)");
  }
  return r.pos();
}

ImuMsg decodeImuRos1(BinaryReader& r) {
  ImuMsg m;
  m.header = readRos1Header(r);
  m.orientation.x = r.readF64();
  m.orientation.y = r.readF64();
  m.orientation.z = r.readF64();
  m.orientation.w = r.readF64();
  r.skip(9 * 8);  // orientation_covariance
  m.angular_velocity.x = r.readF64();
  m.angular_velocity.y = r.readF64();
  m.angular_velocity.z = r.readF64();
  r.skip(9 * 8);  // angular_velocity_covariance
  m.linear_acceleration.x = r.readF64();
  m.linear_acceleration.y = r.readF64();
  m.linear_acceleration.z = r.readF64();
  return m;
}

ImuMsg decodeImuCdr(BinaryReader& r) {
  const size_t origin = beginCdr(r);
  ImuMsg m;
  m.header = readCdrHeader(r, origin);
  r.alignFrom(origin, 8);
  m.orientation.x = r.readF64();
  m.orientation.y = r.readF64();
  m.orientation.z = r.readF64();
  m.orientation.w = r.readF64();
  r.skip(9 * 8);
  m.angular_velocity.x = r.readF64();
  m.angular_velocity.y = r.readF64();
  m.angular_velocity.z = r.readF64();
  r.skip(9 * 8);
  m.linear_acceleration.x = r.readF64();
  m.linear_acceleration.y = r.readF64();
  m.linear_acceleration.z = r.readF64();
  return m;
}

PointCloud2Msg decodePointCloudRos1(BinaryReader& r) {
  PointCloud2Msg m;
  m.header = readRos1Header(r);
  m.height = r.readU32();
  m.width = r.readU32();
  const uint32_t nfields = r.readU32();
  m.fields.reserve(nfields);
  for (uint32_t i = 0; i < nfields; ++i) {
    PointField f;
    f.name = r.readRos1String();
    f.offset = r.readU32();
    f.datatype = r.readU8();
    f.count = r.readU32();
    m.fields.push_back(std::move(f));
  }
  m.is_bigendian = (r.readU8() != 0);
  m.point_step = r.readU32();
  m.row_step = r.readU32();
  const uint32_t data_len = r.readU32();
  m.data = r.readBytes(data_len);
  m.is_dense = (r.remaining() > 0) ? (r.readU8() != 0) : true;
  return m;
}

PointCloud2Msg decodePointCloudCdr(BinaryReader& r) {
  const size_t origin = beginCdr(r);
  PointCloud2Msg m;
  m.header = readCdrHeader(r, origin);
  r.alignFrom(origin, 4);
  m.height = r.readU32();
  m.width = r.readU32();
  const uint32_t nfields = r.readU32();
  m.fields.reserve(nfields);
  for (uint32_t i = 0; i < nfields; ++i) {
    PointField f;
    f.name = r.readCdrString(origin);
    r.alignFrom(origin, 4);
    f.offset = r.readU32();
    f.datatype = r.readU8();
    r.alignFrom(origin, 4);
    f.count = r.readU32();
    m.fields.push_back(std::move(f));
  }
  m.is_bigendian = (r.readU8() != 0);
  r.alignFrom(origin, 4);
  m.point_step = r.readU32();
  m.row_step = r.readU32();
  const uint32_t data_len = r.readU32();
  m.data = r.readBytes(data_len);
  m.is_dense = (r.remaining() > 0) ? (r.readU8() != 0) : true;
  return m;
}

ImageMsg decodeImageRos1(BinaryReader& r) {
  ImageMsg m;
  m.header = readRos1Header(r);
  m.height = r.readU32();
  m.width = r.readU32();
  m.encoding = r.readRos1String();
  m.is_bigendian = (r.readU8() != 0);
  m.step = r.readU32();
  const uint32_t data_len = r.readU32();
  m.data = r.readBytes(data_len);
  return m;
}

ImageMsg decodeImageCdr(BinaryReader& r) {
  const size_t origin = beginCdr(r);
  ImageMsg m;
  m.header = readCdrHeader(r, origin);
  r.alignFrom(origin, 4);
  m.height = r.readU32();
  m.width = r.readU32();
  m.encoding = r.readCdrString(origin);
  m.is_bigendian = (r.readU8() != 0);
  r.alignFrom(origin, 4);
  m.step = r.readU32();
  const uint32_t data_len = r.readU32();
  m.data = r.readBytes(data_len);
  return m;
}

OdometryMsg decodeOdometryRos1(BinaryReader& r) {
  OdometryMsg m;
  m.header = readRos1Header(r);
  m.child_frame_id = r.readRos1String();
  m.position.x = r.readF64();
  m.position.y = r.readF64();
  m.position.z = r.readF64();
  m.orientation.x = r.readF64();
  m.orientation.y = r.readF64();
  m.orientation.z = r.readF64();
  m.orientation.w = r.readF64();
  if (r.remaining() >= 36 * 8) {
    r.skip(36 * 8);  // pose covariance
    if (r.remaining() >= 6 * 8) {
      m.linear_velocity.x = r.readF64();
      m.linear_velocity.y = r.readF64();
      m.linear_velocity.z = r.readF64();
      m.angular_velocity.x = r.readF64();
      m.angular_velocity.y = r.readF64();
      m.angular_velocity.z = r.readF64();
    }
  }
  return m;
}

OdometryMsg decodeOdometryCdr(BinaryReader& r) {
  const size_t origin = beginCdr(r);
  OdometryMsg m;
  m.header = readCdrHeader(r, origin);
  m.child_frame_id = r.readCdrString(origin);
  r.alignFrom(origin, 8);
  m.position.x = r.readF64();
  m.position.y = r.readF64();
  m.position.z = r.readF64();
  m.orientation.x = r.readF64();
  m.orientation.y = r.readF64();
  m.orientation.z = r.readF64();
  m.orientation.w = r.readF64();
  if (r.remaining() >= 36 * 8) {
    r.skip(36 * 8);
    if (r.remaining() >= 6 * 8) {
      m.linear_velocity.x = r.readF64();
      m.linear_velocity.y = r.readF64();
      m.linear_velocity.z = r.readF64();
      m.angular_velocity.x = r.readF64();
      m.angular_velocity.y = r.readF64();
      m.angular_velocity.z = r.readF64();
    }
  }
  return m;
}

NavSatFixMsg decodeNavSatFixRos1(BinaryReader& r) {
  NavSatFixMsg m;
  m.header = readRos1Header(r);
  m.status = r.readI8();
  m.service = r.readU16();
  m.latitude = r.readF64();
  m.longitude = r.readF64();
  m.altitude = r.readF64();
  return m;
}

NavSatFixMsg decodeNavSatFixCdr(BinaryReader& r) {
  const size_t origin = beginCdr(r);
  NavSatFixMsg m;
  m.header = readCdrHeader(r, origin);
  m.status = r.readI8();
  r.alignFrom(origin, 2);
  m.service = r.readU16();
  r.alignFrom(origin, 8);
  m.latitude = r.readF64();
  m.longitude = r.readF64();
  m.altitude = r.readF64();
  return m;
}

double readFieldAsDouble(const uint8_t* ptr, size_t max_bytes, uint32_t offset, uint8_t datatype) {
  switch (datatype) {
    case 1: {  // INT8
      if (offset + 1 > max_bytes) return 0.0;
      return static_cast<double>(static_cast<int8_t>(ptr[offset]));
    }
    case 2: {  // UINT8
      if (offset + 1 > max_bytes) return 0.0;
      return static_cast<double>(ptr[offset]);
    }
    case 3: {  // INT16
      if (offset + 2 > max_bytes) return 0.0;
      int16_t v = 0;
      std::memcpy(&v, ptr + offset, 2);
      return static_cast<double>(v);
    }
    case 4: {  // UINT16
      if (offset + 2 > max_bytes) return 0.0;
      uint16_t v = 0;
      std::memcpy(&v, ptr + offset, 2);
      return static_cast<double>(v);
    }
    case 5: {  // INT32
      if (offset + 4 > max_bytes) return 0.0;
      int32_t v = 0;
      std::memcpy(&v, ptr + offset, 4);
      return static_cast<double>(v);
    }
    case 6: {  // UINT32
      if (offset + 4 > max_bytes) return 0.0;
      uint32_t v = 0;
      std::memcpy(&v, ptr + offset, 4);
      return static_cast<double>(v);
    }
    case 7: {  // FLOAT32
      if (offset + 4 > max_bytes) return 0.0;
      float v = 0.0F;
      std::memcpy(&v, ptr + offset, 4);
      return static_cast<double>(v);
    }
    case 8: {  // FLOAT64
      if (offset + 8 > max_bytes) return 0.0;
      double v = 0.0;
      std::memcpy(&v, ptr + offset, 8);
      return v;
    }
    default:
      return 0.0;
  }
}

}  // namespace

std::string normalizeMsgType(const std::string& msgtype) {
  const size_t first = msgtype.find('/');
  if (first == std::string::npos) return msgtype;
  if (msgtype.find('/', first + 1) != std::string::npos) {
    return msgtype;  // already pkg/msg/Type
  }
  return msgtype.substr(0, first) + "/msg/" + msgtype.substr(first + 1);
}

std::vector<CloudPoint> extractCloudPoints(const PointCloud2Msg& cloud) {
  std::vector<CloudPoint> out;
  if (cloud.point_step == 0 || cloud.data.empty()) return out;

  const size_t declared = static_cast<size_t>(cloud.width) * static_cast<size_t>(cloud.height);
  const size_t max_in_buf = cloud.data.size() / static_cast<size_t>(cloud.point_step);
  const size_t n = std::min(declared, max_in_buf);
  if (n == 0) return out;

  const PointField* fx = nullptr;
  const PointField* fy = nullptr;
  const PointField* fz = nullptr;
  const PointField* fi = nullptr;
  const PointField* ft = nullptr;
  const PointField* fring = nullptr;
  const PointField* ftag = nullptr;

  for (const auto& f : cloud.fields) {
    if (f.name == "x") fx = &f;
    else if (f.name == "y") fy = &f;
    else if (f.name == "z") fz = &f;
    else if (f.name == "intensity" || f.name == "i") fi = &f;
    else if (f.name == "time" || f.name == "t" || f.name == "offset_time") ft = &f;
    else if (f.name == "ring" || f.name == "line") fring = &f;
    else if (f.name == "tag") ftag = &f;
  }

  out.reserve(n);
  const bool time_is_ns = (ft != nullptr && (ft->datatype == 5 || ft->datatype == 6) &&
                           ft->name == "offset_time");

  for (size_t idx = 0; idx < n; ++idx) {
    const uint8_t* pt_ptr = cloud.data.data() + idx * static_cast<size_t>(cloud.point_step);
    const size_t pt_avail = cloud.data.size() - idx * static_cast<size_t>(cloud.point_step);
    CloudPoint p;
    if (fx) p.x = static_cast<float>(readFieldAsDouble(pt_ptr, pt_avail, fx->offset, fx->datatype));
    if (fy) p.y = static_cast<float>(readFieldAsDouble(pt_ptr, pt_avail, fy->offset, fy->datatype));
    if (fz) p.z = static_cast<float>(readFieldAsDouble(pt_ptr, pt_avail, fz->offset, fz->datatype));
    if (fi) p.intensity = static_cast<float>(readFieldAsDouble(pt_ptr, pt_avail, fi->offset, fi->datatype));
    if (ft) {
      const double tval = readFieldAsDouble(pt_ptr, pt_avail, ft->offset, ft->datatype);
      p.relative_time_s = static_cast<float>(time_is_ns ? (tval * 1e-9) : tval);
    }
    if (fring) p.ring = static_cast<uint16_t>(readFieldAsDouble(pt_ptr, pt_avail, fring->offset, fring->datatype));
    if (ftag) p.tag = static_cast<uint8_t>(readFieldAsDouble(pt_ptr, pt_avail, ftag->offset, ftag->datatype));
    out.push_back(p);
  }
  return out;
}

ParsedMessage MessageDecoder::decode(const RawMessage& raw) {
  const auto t0 = std::chrono::steady_clock::now();

  ParsedMessage out;
  out.topic = raw.topic;
  out.msgtype = normalizeMsgType(raw.msgtype);
  out.timestamp_ns = raw.timestamp_ns;
  out.raw_bytes = raw.payload.size();

  BinaryReader r(raw.payload);
  const bool is_ros2 = (raw.bag_version == BagVersion::V3_ROS2);

  if (out.msgtype == "sensor_msgs/msg/PointCloud2") {
    out.payload = is_ros2 ? decodePointCloudCdr(r) : decodePointCloudRos1(r);
  } else if (out.msgtype == "sensor_msgs/msg/Imu") {
    out.payload = is_ros2 ? decodeImuCdr(r) : decodeImuRos1(r);
  } else if (out.msgtype == "sensor_msgs/msg/Image") {
    out.payload = is_ros2 ? decodeImageCdr(r) : decodeImageRos1(r);
  } else if (out.msgtype == "nav_msgs/msg/Odometry") {
    out.payload = is_ros2 ? decodeOdometryCdr(r) : decodeOdometryRos1(r);
  } else if (out.msgtype == "sensor_msgs/msg/NavSatFix") {
    out.payload = is_ros2 ? decodeNavSatFixCdr(r) : decodeNavSatFixRos1(r);
  } else {
    out.payload = UnknownMsg{raw.payload.size()};
  }

  const auto t1 = std::chrono::steady_clock::now();
  const auto dt_ns = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
  stats_.record(out.msgtype, out.raw_bytes, dt_ns);
  return out;
}

}  // namespace ourrosbag
