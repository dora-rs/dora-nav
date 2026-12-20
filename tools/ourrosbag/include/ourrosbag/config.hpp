#pragma once

#include "ourrosbag/types.hpp"

#include <optional>
#include <string>
#include <vector>

namespace ourrosbag {

struct PlaybackConfig {
  double speed = 1.0;
  bool loop = false;
  double start_time = 0.0;
  std::optional<double> end_time = std::nullopt;
  TimestampMode timestamp_mode = TimestampMode::SHIFTED;
};

struct OutputConfig {
  PointCloudWireFormat pointcloud_format = PointCloudWireFormat::XYZI;
  double imu_accel_scale = 1.0 / 9.80665;  // ROS m/s^2 -> g by default for IMU_JSON consumers
  std::string prefix = "rosbag";
  uint8_t lidar_id = 0;
};

struct BagConfig {
  std::string bag_path;
  std::vector<std::string> topics;
  PlaybackConfig playback;
  OutputConfig output;
};

PointCloudWireFormat parsePointCloudWireFormat(const std::string& name);
const char* pointCloudWireFormatName(PointCloudWireFormat fmt);

TimestampMode parseTimestampMode(const std::string& name);
const char* timestampModeName(TimestampMode mode);

// Loads YAML subset (matching configs/default.yml). Throws std::runtime_error on open/parse error.
BagConfig loadConfig(const std::string& path);

}  // namespace ourrosbag
