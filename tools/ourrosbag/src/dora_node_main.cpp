extern "C" {
#include "node_api.h"
}

#include "ourrosbag/config.hpp"
#include "ourrosbag/dora_runner.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
  std::string config_path = "configs/default.yml";
  if (argc >= 2 && argv[1] && argv[1][0] != '\0') {
    config_path = argv[1];
  } else if (const char* env_cfg = std::getenv("OURROSBAG_CONFIG")) {
    if (*env_cfg) config_path = env_cfg;
  }

  ourrosbag::BagConfig config;
  try {
    config = ourrosbag::loadConfig(config_path);
    if (const char* env_bag = std::getenv("OURROSBAG_BAG_PATH")) {
      if (*env_bag) config.bag_path = env_bag;
    }
    if (const char* env_fmt = std::getenv("POINT_CLOUD_FORMAT")) {
      if (*env_fmt) config.output.pointcloud_format = ourrosbag::parsePointCloudWireFormat(env_fmt);
    }
    if (const char* env_ts = std::getenv("OURROSBAG_TIMESTAMP_MODE")) {
      if (*env_ts) config.playback.timestamp_mode = ourrosbag::parseTimestampMode(env_ts);
    }
  } catch (const std::exception& e) {
    std::cerr << "[ourrosbag_dora] Bad config '" << config_path << "': " << e.what() << "\n";
    return 2;
  }

  void* ctx = init_dora_context_from_env();
  if (!ctx) {
    std::cerr << "[ourrosbag_dora] Failed to initialize Dora context from env\n";
    return 1;
  }

  ourrosbag::DoraRunOptions opts;
  if (const char* env_ctrl = std::getenv("OURROSBAG_CONTROL")) {
    if (std::string(env_ctrl) == "1" || std::string(env_ctrl) == "true") {
      opts.enable_control = true;
    }
  }

  int rc = 0;
  try {
    rc = ourrosbag::runDoraPlayback(ctx, config, opts);
  } catch (const std::exception& e) {
    std::cerr << "[ourrosbag_dora] Runtime error: " << e.what() << "\n";
    free_dora_context(ctx);
    return 1;
  }

  free_dora_context(ctx);
  return rc;
}
