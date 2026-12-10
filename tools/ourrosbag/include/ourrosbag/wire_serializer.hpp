#pragma once

#include "ourrosbag/config.hpp"
#include "ourrosbag/types.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace ourrosbag {

struct WirePacket {
  std::string output_id;
  std::vector<uint8_t> bytes;
  bool is_binary = false;
};

// Maps canonical ROS msgtype -> dora output ID ("pointcloud", "imu", "odometry", "gps", "image", "unknown").
std::string outputIdForMsgType(const std::string& msgtype);

// Binary pointcloud encoders matching contracts/sensor_formats.md:
//   XYZI    : [f64 stamp][u32 N][N x (f32 x, y, z, intensity)]
//   XYZITRR : 40-byte FLIO v1 header + [N x 24B (f32 x,y,z,intensity,rel_time_s; u16 ring; u16 0)]
//   MID360  : 20-byte header + [N x 24B (f32 x,y,z,intensity; u32 offset_ns; u8 tag; u8 line; 2B 0)]
std::vector<uint8_t> serializePointCloudXyzi(double stamp_s, const PointCloud2Msg& cloud);
std::vector<uint8_t> serializePointCloudXyzitrr(uint32_t seq, double stamp_s, const PointCloud2Msg& cloud);
std::vector<uint8_t> serializePointCloudMid360(uint32_t seq, double stamp_s, uint8_t lidar_id,
                                               const PointCloud2Msg& cloud);

// JSON sensor encoders matching contracts/sensor_formats.md & dora-nav node wire formats:
std::string serializeImuJson(uint64_t seq, double stamp_s, const ImuMsg& imu, double accel_scale);
std::string serializeOdometryJson(uint64_t seq, double stamp_s, const OdometryMsg& odom);
std::string serializeNavSatFixJson(uint64_t seq, double stamp_s, const NavSatFixMsg& fix);
std::string serializeImageJson(uint64_t seq, double stamp_s, const ImageMsg& img);

class WireSerializer {
 public:
  explicit WireSerializer(const OutputConfig& config) : config_(config) {}

  WirePacket serialize(const ParsedMessage& msg);

 private:
  OutputConfig config_;
  uint64_t seq_ = 0;
};

}  // namespace ourrosbag
