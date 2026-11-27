// The node's config file (Hunter SE plan 1): argv[1] when given and not empty (a dataflow generated from a robot
// profile passes gen/lidar.json; yaml-cpp reads JSON), else the path the node has always used, relative to apps/.
#pragma once

#include <string>

namespace rslidar_dora {

inline std::string configPath(int argc, char** argv) {
  if (argc > 1 && argv[1] != nullptr && argv[1][0] != '\0') return argv[1];
  return "../modules/drivers/rslidar_sdk/config/config.yaml";
}

}  // namespace rslidar_dora
