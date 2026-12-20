#include "ourrosbag/wire_serializer.hpp"
#include "ourrosbag/msg_decoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>

namespace ourrosbag {

namespace {

template <typename T>
void writePod(std::vector<uint8_t>& buf, size_t offset, const T& val) {
  std::memcpy(buf.data() + offset, &val, sizeof(T));
}

std::string escapeJson(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 4);
  for (char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          out += ' ';
        } else {
          out += c;
        }
        break;
    }
  }
  return out;
}

double resolveStamp(const ParsedMessage& msg, double header_stamp_s) {
  if (msg.output_timestamp_sec > 0.0 && std::isfinite(msg.output_timestamp_sec)) {
    return msg.output_timestamp_sec;
  }
  if (header_stamp_s > 0.0 && std::isfinite(header_stamp_s)) {
    return header_stamp_s;
  }
  return static_cast<double>(msg.timestamp_ns) * 1e-9;
}

// Fast-path descriptor for little-endian FLOAT32 x/y/z PointCloud2 layouts.
struct FastCloudLayout {
  bool ok = false;
  size_t count = 0;
  uint32_t off_x = 0;
  uint32_t off_y = 0;
  uint32_t off_z = 0;
  bool has_i = false;
  uint32_t off_i = 0;
  bool has_t = false;
  uint32_t off_t = 0;
  uint8_t type_t = 0;
  bool t_is_ns = false;
  bool has_ring = false;
  uint32_t off_ring = 0;
  uint8_t type_ring = 0;
  bool has_tag = false;
  uint32_t off_tag = 0;
};

FastCloudLayout inspectFastLayout(const PointCloud2Msg& cloud) {
  FastCloudLayout l;
  if (cloud.is_bigendian || cloud.point_step == 0 || cloud.data.empty()) return l;

  const size_t declared = static_cast<size_t>(cloud.width) * static_cast<size_t>(cloud.height);
  const size_t max_in_buf = cloud.data.size() / static_cast<size_t>(cloud.point_step);
  l.count = std::min(declared, max_in_buf);
  if (l.count == 0) {
    l.ok = true;
    return l;
  }

  bool got_x = false, got_y = false, got_z = false;
  for (const auto& f : cloud.fields) {
    if (f.name == "x") {
      if (f.datatype != 7 || f.offset + 4 > cloud.point_step) return l;
      got_x = true; l.off_x = f.offset;
    } else if (f.name == "y") {
      if (f.datatype != 7 || f.offset + 4 > cloud.point_step) return l;
      got_y = true; l.off_y = f.offset;
    } else if (f.name == "z") {
      if (f.datatype != 7 || f.offset + 4 > cloud.point_step) return l;
      got_z = true; l.off_z = f.offset;
    } else if (f.name == "intensity" || f.name == "i") {
      if (f.datatype != 7 || f.offset + 4 > cloud.point_step) return l;
      l.has_i = true; l.off_i = f.offset;
    } else if (f.name == "time" || f.name == "t" || f.name == "offset_time") {
      if ((f.datatype != 7 && f.datatype != 6 && f.datatype != 5) || f.offset + 4 > cloud.point_step) return l;
      l.has_t = true; l.off_t = f.offset; l.type_t = f.datatype;
      l.t_is_ns = (f.name == "offset_time" && (f.datatype == 5 || f.datatype == 6));
    } else if (f.name == "ring" || f.name == "line") {
      const uint32_t sz = (f.datatype == 2) ? 1U : (f.datatype == 4 ? 2U : (f.datatype == 5 || f.datatype == 6 ? 4U : 0U));
      if (sz == 0 || f.offset + sz > cloud.point_step) return l;
      l.has_ring = true; l.off_ring = f.offset; l.type_ring = f.datatype;
    } else if (f.name == "tag") {
      if (f.datatype != 2 || f.offset + 1 > cloud.point_step) return l;
      l.has_tag = true; l.off_tag = f.offset;
    }
  }
  l.ok = got_x && got_y && got_z;
  return l;
}

inline float readFastTimeSec(const uint8_t* pt, const FastCloudLayout& l) {
  if (!l.has_t) return 0.0F;
  if (l.type_t == 7) {
    float v = 0.0F;
    std::memcpy(&v, pt + l.off_t, 4);
    return v;
  }
  if (l.type_t == 6) {
    uint32_t v = 0;
    std::memcpy(&v, pt + l.off_t, 4);
    return l.t_is_ns ? static_cast<float>(static_cast<double>(v) * 1e-9) : static_cast<float>(v);
  }
  int32_t v = 0;
  std::memcpy(&v, pt + l.off_t, 4);
  return l.t_is_ns ? static_cast<float>(static_cast<double>(v) * 1e-9) : static_cast<float>(v);
}

inline uint16_t readFastRing(const uint8_t* pt, const FastCloudLayout& l) {
  if (!l.has_ring) return 0;
  if (l.type_ring == 4) {
    uint16_t v = 0;
    std::memcpy(&v, pt + l.off_ring, 2);
    return v;
  }
  if (l.type_ring == 2) {
    return static_cast<uint16_t>(pt[l.off_ring]);
  }
  uint32_t v = 0;
  std::memcpy(&v, pt + l.off_ring, 4);
  return static_cast<uint16_t>(v);
}

}  // namespace

std::string outputIdForMsgType(const std::string& msgtype) {
  const std::string norm = normalizeMsgType(msgtype);
  if (norm == "sensor_msgs/msg/PointCloud2") return "pointcloud";
  if (norm == "sensor_msgs/msg/Imu") return "imu";
  if (norm == "sensor_msgs/msg/LaserScan") return "scan";
  if (norm == "nav_msgs/msg/Odometry") return "odometry";
  if (norm == "sensor_msgs/msg/NavSatFix") return "gps";
  if (norm == "sensor_msgs/msg/Image") return "image";
  return "unknown";
}

void serializePointCloudXyziInto(double stamp_s, const PointCloud2Msg& cloud, std::vector<uint8_t>& out) {
  const FastCloudLayout fast = inspectFastLayout(cloud);
  if (fast.ok) {
    const uint32_t count = static_cast<uint32_t>(fast.count);
    out.assign(12U + static_cast<size_t>(count) * 16U, 0);
    writePod(out, 0, stamp_s);
    writePod(out, 8, count);
    size_t off = 12;
    const uint8_t* base = cloud.data.data();
    const size_t step = cloud.point_step;
    for (size_t i = 0; i < fast.count; ++i) {
      const uint8_t* pt = base + i * step;
      std::memcpy(out.data() + off + 0, pt + fast.off_x, 4);
      std::memcpy(out.data() + off + 4, pt + fast.off_y, 4);
      std::memcpy(out.data() + off + 8, pt + fast.off_z, 4);
      if (fast.has_i) {
        std::memcpy(out.data() + off + 12, pt + fast.off_i, 4);
      }
      off += 16;
    }
    return;
  }

  const auto pts = extractCloudPoints(cloud);
  const uint32_t count = static_cast<uint32_t>(pts.size());
  out.assign(12U + static_cast<size_t>(count) * 16U, 0);
  writePod(out, 0, stamp_s);
  writePod(out, 8, count);
  size_t off = 12;
  for (const auto& pt : pts) {
    writePod(out, off, pt.x);
    writePod(out, off + 4, pt.y);
    writePod(out, off + 8, pt.z);
    writePod(out, off + 12, pt.intensity);
    off += 16;
  }
}

void serializePointCloudXyzitrrInto(uint32_t seq, double stamp_s, const PointCloud2Msg& cloud,
                                    std::vector<uint8_t>& out) {
  const FastCloudLayout fast = inspectFastLayout(cloud);
  const auto write_header = [&](uint32_t count) {
    const uint32_t payload_bytes = count * 24U;
    out.assign(40U + static_cast<size_t>(payload_bytes), 0);
    std::memcpy(out.data(), "FLIO", 4);
    out[4] = 1;
    out[5] = 0;
    out[6] = 1;
    out[7] = 0x03;
    writePod(out, 8, static_cast<uint16_t>(40));
    writePod(out, 10, static_cast<uint16_t>(24));
    writePod(out, 12, seq);
    writePod(out, 16, stamp_s);
    writePod(out, 24, count);
    writePod(out, 28, payload_bytes);
    out[32] = 3;
  };

  if (fast.ok) {
    const uint32_t count = static_cast<uint32_t>(fast.count);
    write_header(count);
    size_t off = 40;
    const uint8_t* base = cloud.data.data();
    const size_t step = cloud.point_step;
    for (size_t i = 0; i < fast.count; ++i) {
      const uint8_t* pt = base + i * step;
      std::memcpy(out.data() + off + 0, pt + fast.off_x, 4);
      std::memcpy(out.data() + off + 4, pt + fast.off_y, 4);
      std::memcpy(out.data() + off + 8, pt + fast.off_z, 4);
      if (fast.has_i) std::memcpy(out.data() + off + 12, pt + fast.off_i, 4);
      const float rel_t = readFastTimeSec(pt, fast);
      const uint16_t ring = readFastRing(pt, fast);
      writePod(out, off + 16, rel_t);
      writePod(out, off + 20, ring);
      off += 24;
    }
    return;
  }

  const auto pts = extractCloudPoints(cloud);
  const uint32_t count = static_cast<uint32_t>(pts.size());
  write_header(count);
  size_t off = 40;
  for (const auto& pt : pts) {
    writePod(out, off, pt.x);
    writePod(out, off + 4, pt.y);
    writePod(out, off + 8, pt.z);
    writePod(out, off + 12, pt.intensity);
    writePod(out, off + 16, pt.relative_time_s);
    writePod(out, off + 20, pt.ring);
    off += 24;
  }
}

void serializePointCloudMid360Into(uint32_t seq, double stamp_s, uint8_t lidar_id,
                                   const PointCloud2Msg& cloud, std::vector<uint8_t>& out) {
  const FastCloudLayout fast = inspectFastLayout(cloud);
  const auto write_header = [&](uint32_t count) {
    out.assign(20U + static_cast<size_t>(count) * 24U, 0);
    writePod(out, 0, seq);
    writePod(out, 8, stamp_s);
    out[16] = lidar_id;
  };

  if (fast.ok) {
    const uint32_t count = static_cast<uint32_t>(fast.count);
    write_header(count);
    size_t off = 20;
    const uint8_t* base = cloud.data.data();
    const size_t step = cloud.point_step;
    for (size_t i = 0; i < fast.count; ++i) {
      const uint8_t* pt = base + i * step;
      std::memcpy(out.data() + off + 0, pt + fast.off_x, 4);
      std::memcpy(out.data() + off + 4, pt + fast.off_y, 4);
      std::memcpy(out.data() + off + 8, pt + fast.off_z, 4);
      if (fast.has_i) std::memcpy(out.data() + off + 12, pt + fast.off_i, 4);
      uint32_t offset_ns = 0;
      if (fast.has_t) {
        if (fast.t_is_ns && fast.type_t == 6) {
          std::memcpy(&offset_ns, pt + fast.off_t, 4);
        } else {
          const double rel_ns_d = std::max(0.0, static_cast<double>(readFastTimeSec(pt, fast)) * 1e9);
          offset_ns = static_cast<uint32_t>(
              std::min(rel_ns_d, static_cast<double>(std::numeric_limits<uint32_t>::max())));
        }
      }
      writePod(out, off + 16, offset_ns);
      out[off + 20] = fast.has_tag ? pt[fast.off_tag] : 0;
      out[off + 21] = static_cast<uint8_t>(readFastRing(pt, fast) & 0xFFU);
      off += 24;
    }
    return;
  }

  const auto pts = extractCloudPoints(cloud);
  const uint32_t count = static_cast<uint32_t>(pts.size());
  write_header(count);
  size_t off = 20;
  for (const auto& pt : pts) {
    const double rel_ns_d = std::max(0.0, static_cast<double>(pt.relative_time_s) * 1e9);
    const uint32_t offset_ns = static_cast<uint32_t>(
        std::min(rel_ns_d, static_cast<double>(std::numeric_limits<uint32_t>::max())));
    writePod(out, off, pt.x);
    writePod(out, off + 4, pt.y);
    writePod(out, off + 8, pt.z);
    writePod(out, off + 12, pt.intensity);
    writePod(out, off + 16, offset_ns);
    out[off + 20] = pt.tag;
    out[off + 21] = static_cast<uint8_t>(pt.ring & 0xFFU);
    off += 24;
  }
}

std::vector<uint8_t> serializePointCloudXyzi(double stamp_s, const PointCloud2Msg& cloud) {
  std::vector<uint8_t> out;
  serializePointCloudXyziInto(stamp_s, cloud, out);
  return out;
}

std::vector<uint8_t> serializePointCloudXyzitrr(uint32_t seq, double stamp_s, const PointCloud2Msg& cloud) {
  std::vector<uint8_t> out;
  serializePointCloudXyzitrrInto(seq, stamp_s, cloud, out);
  return out;
}

std::vector<uint8_t> serializePointCloudMid360(uint32_t seq, double stamp_s, uint8_t lidar_id,
                                               const PointCloud2Msg& cloud) {
  std::vector<uint8_t> out;
  serializePointCloudMid360Into(seq, stamp_s, lidar_id, cloud, out);
  return out;
}

void serializeLaserScanSensorV1Into(double stamp_s, const LaserScanMsg& scan, std::vector<uint8_t>& out) {
  const uint32_t n = static_cast<uint32_t>(scan.ranges.size());
  out.resize(40U + static_cast<size_t>(n) * 4U);
  const double scan_time = static_cast<double>(scan.scan_time);
  writePod(out, 0, stamp_s);
  writePod(out, 8, scan_time);
  writePod(out, 16, scan.angle_min);
  writePod(out, 20, scan.angle_increment);
  writePod(out, 24, scan.time_increment);
  writePod(out, 28, scan.range_min);
  writePod(out, 32, scan.range_max);
  writePod(out, 36, n);
  if (n > 0) {
    std::memcpy(out.data() + 40, scan.ranges.data(), static_cast<size_t>(n) * 4U);
  }
}

std::vector<uint8_t> serializeLaserScanSensorV1(double stamp_s, const LaserScanMsg& scan) {
  std::vector<uint8_t> out;
  serializeLaserScanSensorV1Into(stamp_s, scan, out);
  return out;
}

std::string serializeImuJson(uint64_t seq, double stamp_s, const ImuMsg& imu, double accel_scale) {
  std::ostringstream os;
  os << std::setprecision(15);
  os << "{\"header\":{\"timestamp\":" << stamp_s
     << ",\"seq\":" << seq
     << ",\"frame_id\":\"" << escapeJson(imu.header.frame_id) << "\"}"
     << ",\"linear_acceleration\":{\"x\":" << (imu.linear_acceleration.x * accel_scale)
     << ",\"y\":" << (imu.linear_acceleration.y * accel_scale)
     << ",\"z\":" << (imu.linear_acceleration.z * accel_scale) << "}"
     << ",\"angular_velocity\":{\"x\":" << imu.angular_velocity.x
     << ",\"y\":" << imu.angular_velocity.y
     << ",\"z\":" << imu.angular_velocity.z << "}"
     << ",\"orientation\":{\"x\":" << imu.orientation.x
     << ",\"y\":" << imu.orientation.y
     << ",\"z\":" << imu.orientation.z
     << ",\"w\":" << imu.orientation.w << "}}";
  return os.str();
}

std::string serializeOdometryJson(uint64_t seq, double stamp_s, const OdometryMsg& odom) {
  std::ostringstream os;
  os << std::setprecision(15);
  os << "{\"header\":{\"timestamp\":" << stamp_s
     << ",\"seq\":" << seq
     << ",\"frame_id\":\"" << escapeJson(odom.header.frame_id) << "\""
     << ",\"child_frame_id\":\"" << escapeJson(odom.child_frame_id) << "\"}"
     << ",\"pose\":{\"position\":{\"x\":" << odom.position.x
     << ",\"y\":" << odom.position.y
     << ",\"z\":" << odom.position.z << "}"
     << ",\"orientation\":{\"x\":" << odom.orientation.x
     << ",\"y\":" << odom.orientation.y
     << ",\"z\":" << odom.orientation.z
     << ",\"w\":" << odom.orientation.w << "}}"
     << ",\"twist\":{\"linear\":{\"x\":" << odom.linear_velocity.x
     << ",\"y\":" << odom.linear_velocity.y
     << ",\"z\":" << odom.linear_velocity.z << "}"
     << ",\"angular\":{\"x\":" << odom.angular_velocity.x
     << ",\"y\":" << odom.angular_velocity.y
     << ",\"z\":" << odom.angular_velocity.z << "}}}";
  return os.str();
}

std::string serializeNavSatFixJson(uint64_t seq, double stamp_s, const NavSatFixMsg& fix) {
  std::ostringstream os;
  os << std::setprecision(15);
  os << "{\"header\":{\"timestamp\":" << stamp_s
     << ",\"seq\":" << seq
     << ",\"frame_id\":\"" << escapeJson(fix.header.frame_id) << "\"}"
     << ",\"status\":" << static_cast<int>(fix.status)
     << ",\"service\":" << fix.service
     << ",\"latitude\":" << fix.latitude
     << ",\"longitude\":" << fix.longitude
     << ",\"altitude\":" << fix.altitude << "}";
  return os.str();
}

std::string serializeImageJson(uint64_t seq, double stamp_s, const ImageMsg& img) {
  std::ostringstream os;
  os << std::setprecision(15);
  os << "{\"header\":{\"timestamp\":" << stamp_s
     << ",\"seq\":" << seq
     << ",\"frame_id\":\"" << escapeJson(img.header.frame_id) << "\"}"
     << ",\"width\":" << img.width
     << ",\"height\":" << img.height
     << ",\"encoding\":\"" << escapeJson(img.encoding) << "\""
     << ",\"step\":" << img.step
     << ",\"data_size\":" << img.data.size() << "}";
  return os.str();
}

void WireSerializer::serializeInto(const ParsedMessage& msg, WirePacket& out) {
  out.output_id = outputIdForMsgType(msg.msgtype);
  if (out.output_id == "unknown") {
    out.is_binary = false;
    const auto* unk = std::get_if<UnknownMsg>(&msg.payload);
    std::ostringstream os;
    os << "{\"topic\":\"" << escapeJson(msg.topic)
       << "\",\"msgtype\":\"" << escapeJson(msg.msgtype)
       << "\",\"timestamp_ns\":" << msg.timestamp_ns
       << ",\"raw_size\":" << (unk ? unk->raw_size : 0) << "}";
    const std::string j = os.str();
    out.bytes.assign(j.begin(), j.end());
    return;
  }

  ++seq_;
  if (const auto* pc = std::get_if<PointCloud2Msg>(&msg.payload)) {
    const double stamp = resolveStamp(msg, pc->header.stamp_sec);
    out.is_binary = true;
    switch (config_.pointcloud_format) {
      case PointCloudWireFormat::XYZI:
        serializePointCloudXyziInto(stamp, *pc, out.bytes);
        break;
      case PointCloudWireFormat::XYZITRR:
        serializePointCloudXyzitrrInto(static_cast<uint32_t>(seq_), stamp, *pc, out.bytes);
        break;
      case PointCloudWireFormat::MID360:
        serializePointCloudMid360Into(static_cast<uint32_t>(seq_), stamp, config_.lidar_id, *pc, out.bytes);
        break;
    }
    return;
  }

  if (const auto* scan = std::get_if<LaserScanMsg>(&msg.payload)) {
    const double stamp = resolveStamp(msg, scan->header.stamp_sec);
    out.is_binary = true;
    serializeLaserScanSensorV1Into(stamp, *scan, out.bytes);
    return;
  }

  out.is_binary = false;
  if (const auto* imu = std::get_if<ImuMsg>(&msg.payload)) {
    const double stamp = resolveStamp(msg, imu->header.stamp_sec);
    const std::string j = serializeImuJson(seq_, stamp, *imu, config_.imu_accel_scale);
    out.bytes.assign(j.begin(), j.end());
    return;
  }

  if (const auto* odom = std::get_if<OdometryMsg>(&msg.payload)) {
    const double stamp = resolveStamp(msg, odom->header.stamp_sec);
    const std::string j = serializeOdometryJson(seq_, stamp, *odom);
    out.bytes.assign(j.begin(), j.end());
    return;
  }

  if (const auto* fix = std::get_if<NavSatFixMsg>(&msg.payload)) {
    const double stamp = resolveStamp(msg, fix->header.stamp_sec);
    const std::string j = serializeNavSatFixJson(seq_, stamp, *fix);
    out.bytes.assign(j.begin(), j.end());
    return;
  }

  if (const auto* img = std::get_if<ImageMsg>(&msg.payload)) {
    const double stamp = resolveStamp(msg, img->header.stamp_sec);
    const std::string j = serializeImageJson(seq_, stamp, *img);
    out.bytes.assign(j.begin(), j.end());
    return;
  }
}

WirePacket WireSerializer::serialize(const ParsedMessage& msg) {
  WirePacket pkt;
  serializeInto(msg, pkt);
  return pkt;
}

}  // namespace ourrosbag
