#pragma once

#include "ourrosbag/stats.hpp"
#include "ourrosbag/types.hpp"

#include <string>
#include <vector>

namespace ourrosbag {

// Normalizes ROS1 ("sensor_msgs/Imu") and ROS2 ("sensor_msgs/msg/Imu") type strings
// into canonical "pkg/msg/Type" form.
std::string normalizeMsgType(const std::string& msgtype);

// Extracts points from PointCloud2Msg according to its field descriptors.
// Supports FLOAT32/FLOAT64 for x/y/z/intensity/time/t/offset_time and UINT16/INT32/UINT8 for ring/line/tag.
std::vector<CloudPoint> extractCloudPoints(const PointCloud2Msg& cloud);

class MessageDecoder {
 public:
  MessageDecoder() = default;

  ParsedMessage decode(const RawMessage& raw);

  const StatsTracker& stats() const { return stats_; }
  StatsTracker& stats() { return stats_; }

 private:
  StatsTracker stats_;
};

}  // namespace ourrosbag
