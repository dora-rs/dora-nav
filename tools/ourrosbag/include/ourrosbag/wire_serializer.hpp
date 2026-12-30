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

// Maps canonical ROS msgtype -> dora output ID
// ("pointcloud", "imu", "scan", "odometry", "gps", "image", "unknown").
std::string outputIdForMsgType(const std::string& msgtype);

// Binary pointcloud encoders matching contracts/sensor_formats.md:
//   XYZI    : [f64 stamp][u32 N][N x (f32 x, y, z, intensity)]
//   XYZITRR : 40-byte FLIO v1 header + [N x 24B (f32 x,y,z,intensity,rel_time_s; u16 ring; u16 0)]
//   MID360  : 20-byte header + [N x 24B (f32 x,y,z,intensity; u32 offset_ns; u8 tag; u8 line; 2B 0)]
void serializePointCloudXyziInto(double stamp_s, const PointCloud2Msg& cloud, std::vector<uint8_t>& out);
void serializePointCloudXyzitrrInto(uint32_t seq, double stamp_s, const PointCloud2Msg& cloud,
                                    std::vector<uint8_t>& out);
void serializePointCloudMid360Into(uint32_t seq, double stamp_s, uint8_t lidar_id,
                                   const PointCloud2Msg& cloud, std::vector<uint8_t>& out);

std::vector<uint8_t> serializePointCloudXyzi(double stamp_s, const PointCloud2Msg& cloud);
std::vector<uint8_t> serializePointCloudXyzitrr(uint32_t seq, double stamp_s, const PointCloud2Msg& cloud);
std::vector<uint8_t> serializePointCloudMid360(uint32_t seq, double stamp_s, uint8_t lidar_id,
                                               const PointCloud2Msg& cloud);

// Binary 2D LaserScan encoder matching docs/SENSOR_CONTRACT.md (scan.sensor/v1):
//   [f64 stamp][f64 scan_time][f32 angle_min][f32 angle_increment][f32 time_increment]
//   [f32 range_min][f32 range_max][u32 n][n x f32 ranges]
void serializeLaserScanSensorV1Into(double stamp_s, const LaserScanMsg& scan, std::vector<uint8_t>& out);
std::vector<uint8_t> serializeLaserScanSensorV1(double stamp_s, const LaserScanMsg& scan);

// JSON sensor encoders matching contracts/sensor_formats.md & dora-nav node wire formats:
std::string serializeImuJson(uint64_t seq, double stamp_s, const ImuMsg& imu, double accel_scale);
std::string serializeOdometryJson(uint64_t seq, double stamp_s, const OdometryMsg& odom);
std::string serializeNavSatFixJson(uint64_t seq, double stamp_s, const NavSatFixMsg& fix);
std::string serializeImageJson(uint64_t seq, double stamp_s, const ImageMsg& img);

class WireSerializer {
 public:
  explicit WireSerializer(const OutputConfig& config) : config_(config) {}

  void serializeInto(const ParsedMessage& msg, WirePacket& out);
  WirePacket serialize(const ParsedMessage& msg);

  uint64_t emittedSequence() const { return seq_; }

 private:
  OutputConfig config_;
  uint64_t seq_ = 0;
};

}  // namespace ourrosbag
