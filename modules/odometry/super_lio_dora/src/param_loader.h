// Super-LIO parameters from a ROS 2 parameter file (/**: ros__parameters: ...), without ROS.
#ifndef SUPER_LIO_DORA_PARAM_LOADER_H_
#define SUPER_LIO_DORA_PARAM_LOADER_H_

#include <string>

namespace LI2Sup {

// Values ROSWrapper read in its constructor/setupParams (not g_* globals) that the dora node needs.
struct DoraParams {
  std::string global_frame = "world";       // lio.ros.global_frame
  std::string robot_frame = "base_link";    // lio.ros.robot_frame
  // lio.dora.point_format: the pointcloud input's wire format, rendered from the lidar driver's point_format
  // (tools/profile); absent = MID360. Only the declared format is parsed. One of kPointFormats, else the load fails.
  std::string point_format = "MID360";
};

// The point formats super_lio_dora parses (a subset of tools/profile's POINT_FORMATS; XYZI has no per-point time,
// which the deskewing needs). tools/profile/tests/test_point_formats.py checks this list against the profile schema.
inline constexpr const char* kPointFormats[] = {"MID360", "XYZITRR"};

// Same keys, types, defaults and derived values as ROSWrapper.cpp LoadParamFromRos (every g_* is assigned on each
// call; missing keys take the LoadParamFromRos default). Accepts dotted keys ("lio.sensor.blind: 0.5") and nested
// maps. Returns false (and logs the path) when the file is missing or not valid YAML, or lio.dora.point_format is not
// one of kPointFormats.
bool LoadParamFromYaml(const std::string& path, DoraParams* extra = nullptr);

}  // namespace LI2Sup

#endif  // SUPER_LIO_DORA_PARAM_LOADER_H_
