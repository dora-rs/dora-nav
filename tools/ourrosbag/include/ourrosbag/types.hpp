#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace ourrosbag {

enum class BagVersion {
  V2_ROS1,
  V3_ROS2,
};

enum class PointCloudWireFormat {
  XYZI,
  XYZITRR,
  MID360,
};

enum class TimestampMode {
  BAG,
  SHIFTED,
  REALTIME,
};

struct TopicInfo {
  std::string name;
  std::string msgtype;
  uint64_t message_count = 0;
};

struct V3Metadata {
  std::string storage_identifier = "unknown";
  uint64_t duration_ns = 0;
  uint64_t message_count = 0;
  std::vector<std::string> relative_file_paths;
  std::vector<TopicInfo> topics;
};

struct RawMessage {
  std::string topic;
  std::string msgtype;
  uint64_t timestamp_ns = 0;
  BagVersion bag_version = BagVersion::V2_ROS1;
  std::vector<uint8_t> payload;
};

struct HeaderMsg {
  uint32_t seq = 0;
  double stamp_sec = 0.0;
  std::string frame_id;
};

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct Quat {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
};

struct PointField {
  std::string name;
  uint32_t offset = 0;
  uint8_t datatype = 0;
  uint32_t count = 1;
};

struct PointCloud2Msg {
  HeaderMsg header;
  uint32_t height = 0;
  uint32_t width = 0;
  std::vector<PointField> fields;
  bool is_bigendian = false;
  uint32_t point_step = 0;
  uint32_t row_step = 0;
  std::vector<uint8_t> data;
  bool is_dense = true;
};

struct CloudPoint {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
  float relative_time_s = 0.0F;
  uint16_t ring = 0;
  uint8_t tag = 0;
};

struct ImuMsg {
  HeaderMsg header;
  Quat orientation;
  Vec3 angular_velocity;
  Vec3 linear_acceleration;
};

struct ImageMsg {
  HeaderMsg header;
  uint32_t height = 0;
  uint32_t width = 0;
  std::string encoding;
  bool is_bigendian = false;
  uint32_t step = 0;
  std::vector<uint8_t> data;
};

struct LaserScanMsg {
  HeaderMsg header;
  float angle_min = 0.0F;
  float angle_max = 0.0F;
  float angle_increment = 0.0F;
  float time_increment = 0.0F;
  float scan_time = 0.0F;
  float range_min = 0.0F;
  float range_max = 0.0F;
  std::vector<float> ranges;
  std::vector<float> intensities;
};

struct OdometryMsg {
  HeaderMsg header;
  std::string child_frame_id;
  Vec3 position;
  Quat orientation;
  Vec3 linear_velocity;
  Vec3 angular_velocity;
};

struct NavSatFixMsg {
  HeaderMsg header;
  int8_t status = 0;
  uint16_t service = 0;
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
};

struct UnknownMsg {
  size_t raw_size = 0;
};

using DecodedPayload = std::variant<
    PointCloud2Msg,
    ImuMsg,
    ImageMsg,
    LaserScanMsg,
    OdometryMsg,
    NavSatFixMsg,
    UnknownMsg>;

struct ParsedMessage {
  std::string topic;
  std::string msgtype;
  uint64_t timestamp_ns = 0;
  // Populated by Player according to TimestampMode; <= 0 means fall back to header/bag stamp.
  double output_timestamp_sec = 0.0;
  size_t raw_bytes = 0;
  DecodedPayload payload;
};

}  // namespace ourrosbag
