// Super-LIO parameters from a ROS 2 parameter file (/**: ros__parameters: ...), without ROS.
#ifndef SUPER_LIO_DORA_PARAM_LOADER_H_
#define SUPER_LIO_DORA_PARAM_LOADER_H_

#include <string>

namespace LI2Sup {

// Values ROSWrapper read in its constructor/setupParams (not g_* globals) that the dora node needs.
struct DoraParams {
  std::string global_frame = "world";       // lio.ros.global_frame
  std::string robot_frame = "base_link";    // lio.ros.robot_frame
};

// Same keys, types, defaults and derived values as ROSWrapper.cpp LoadParamFromRos (every g_* is assigned on each
// call; missing keys take the LoadParamFromRos default). Accepts dotted keys ("lio.sensor.blind: 0.5") and nested
// maps. Returns false (and logs the path) when the file is missing or not valid YAML.
bool LoadParamFromYaml(const std::string& path, DoraParams* extra = nullptr);

}  // namespace LI2Sup

#endif  // SUPER_LIO_DORA_PARAM_LOADER_H_
