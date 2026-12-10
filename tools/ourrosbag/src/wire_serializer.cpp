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

double resolveStamp(double header_stamp_s, uint64_t bag_timestamp_ns) {
  if (header_stamp_s > 0.0 && std::isfinite(header_stamp_s)) {
    return header_stamp_s;
  }
  return static_cast<double>(bag_timestamp_ns) * 1e-9;
}

}  // namespace

std::string outputIdForMsgType(const std::string& msgtype) {
  const std::string norm = normalizeMsgType(msgtype);
  if (norm == "sensor_msgs/msg/PointCloud2") return "pointcloud";
  if (norm == "sensor_msgs/msg/Imu") return "imu";
  if (norm == "nav_msgs/msg/Odometry") return "odometry";
  if (norm == "sensor_msgs/msg/NavSatFix") return "gps";
  if (norm == "sensor_msgs/msg/Image") return "image";
  return "unknown";
}

std::vector<uint8_t> serializePointCloudXyzi(double stamp_s, const PointCloud2Msg& cloud) {
  const auto pts = extractCloudPoints(cloud);
  const uint32_t count = static_cast<uint32_t>(pts.size());
  std::vector<uint8_t> out(12U + static_cast<size_t>(count) * 16U, 0);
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
  return out;
}

std::vector<uint8_t> serializePointCloudXyzitrr(uint32_t seq, double stamp_s, const PointCloud2Msg& cloud) {
  const auto pts = extractCloudPoints(cloud);
  const uint32_t count = static_cast<uint32_t>(pts.size());
  const uint32_t payload_bytes = count * 24U;
  std::vector<uint8_t> out(40U + static_cast<size_t>(payload_bytes), 0);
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
  return out;
}

std::vector<uint8_t> serializePointCloudMid360(uint32_t seq, double stamp_s, uint8_t lidar_id,
                                               const PointCloud2Msg& cloud) {
  const auto pts = extractCloudPoints(cloud);
  const uint32_t count = static_cast<uint32_t>(pts.size());
  std::vector<uint8_t> out(20U + static_cast<size_t>(count) * 24U, 0);
  writePod(out, 0, seq);
  writePod(out, 8, stamp_s);
  out[16] = lidar_id;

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

WirePacket WireSerializer::serialize(const ParsedMessage& msg) {
  ++seq_;
  WirePacket pkt;
  pkt.output_id = outputIdForMsgType(msg.msgtype);

  if (const auto* pc = std::get_if<PointCloud2Msg>(&msg.payload)) {
    const double stamp = resolveStamp(pc->header.stamp_sec, msg.timestamp_ns);
    pkt.is_binary = true;
    switch (config_.pointcloud_format) {
      case PointCloudWireFormat::XYZI:
        pkt.bytes = serializePointCloudXyzi(stamp, *pc);
        break;
      case PointCloudWireFormat::XYZITRR:
        pkt.bytes = serializePointCloudXyzitrr(static_cast<uint32_t>(seq_), stamp, *pc);
        break;
      case PointCloudWireFormat::MID360:
        pkt.bytes = serializePointCloudMid360(static_cast<uint32_t>(seq_), stamp, config_.lidar_id, *pc);
        break;
    }
    return pkt;
  }

  if (const auto* imu = std::get_if<ImuMsg>(&msg.payload)) {
    const double stamp = resolveStamp(imu->header.stamp_sec, msg.timestamp_ns);
    const std::string j = serializeImuJson(seq_, stamp, *imu, config_.imu_accel_scale);
    pkt.bytes.assign(j.begin(), j.end());
    return pkt;
  }

  if (const auto* odom = std::get_if<OdometryMsg>(&msg.payload)) {
    const double stamp = resolveStamp(odom->header.stamp_sec, msg.timestamp_ns);
    const std::string j = serializeOdometryJson(seq_, stamp, *odom);
    pkt.bytes.assign(j.begin(), j.end());
    return pkt;
  }

  if (const auto* fix = std::get_if<NavSatFixMsg>(&msg.payload)) {
    const double stamp = resolveStamp(fix->header.stamp_sec, msg.timestamp_ns);
    const std::string j = serializeNavSatFixJson(seq_, stamp, *fix);
    pkt.bytes.assign(j.begin(), j.end());
    return pkt;
  }

  if (const auto* img = std::get_if<ImageMsg>(&msg.payload)) {
    const double stamp = resolveStamp(img->header.stamp_sec, msg.timestamp_ns);
    const std::string j = serializeImageJson(seq_, stamp, *img);
    pkt.bytes.assign(j.begin(), j.end());
    return pkt;
  }

  const auto* unk = std::get_if<UnknownMsg>(&msg.payload);
  std::ostringstream os;
  os << "{\"topic\":\"" << escapeJson(msg.topic)
     << "\",\"msgtype\":\"" << escapeJson(msg.msgtype)
     << "\",\"timestamp_ns\":" << msg.timestamp_ns
     << ",\"raw_size\":" << (unk ? unk->raw_size : 0) << "}";
  const std::string j = os.str();
  pkt.bytes.assign(j.begin(), j.end());
  return pkt;
}

}  // namespace ourrosbag
