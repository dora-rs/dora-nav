// rslidar_dora_node's config path (Hunter SE plan 1, Task 1.1): argv[1] when given, else the old hard-coded path; the
// generator writes gen/lidar.json, which yaml-cpp must read as YAML.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <fstream>
#include <string>

#include "config_path.h"

TEST(ConfigPath, DefaultWithoutArg) {
  char a0[] = "node";
  char* v[] = {a0};
  EXPECT_EQ(rslidar_dora::configPath(1, v), "../modules/drivers/rslidar_sdk/config/config.yaml");
}

TEST(ConfigPath, EmptyArgKeepsDefault) {
  char a0[] = "node", a1[] = "";
  char* v[] = {a0, a1};
  EXPECT_EQ(rslidar_dora::configPath(2, v), "../modules/drivers/rslidar_sdk/config/config.yaml");
}

TEST(ConfigPath, ArgWins) {
  char a0[] = "node", a1[] = "gen/lidar.json";
  char* v[] = {a0, a1};
  EXPECT_EQ(rslidar_dora::configPath(2, v), "gen/lidar.json");
}

TEST(ConfigPath, JsonLoadsAsYaml) {
  const std::string path = ::testing::TempDir() + "rslidar_config_test.json";
  {
    std::ofstream f(path);
    f << R"({"common": {"msg_source": 1, "send_point_cloud_dora": true},
             "lidar": [{"driver": {"lidar_type": "RSHELIOS_16P", "msop_port": 6699}}]})";
  }
  const YAML::Node c = YAML::LoadFile(path);
  EXPECT_EQ(c["lidar"][0]["driver"]["lidar_type"].as<std::string>(), "RSHELIOS_16P");
  EXPECT_EQ(c["lidar"][0]["driver"]["msop_port"].as<uint16_t>(), 6699);
  EXPECT_TRUE(c["common"]["send_point_cloud_dora"].as<bool>());
  std::remove(path.c_str());
}
