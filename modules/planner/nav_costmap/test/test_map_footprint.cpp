// OccupancyGrid loading (map_server trinary semantics) and the robot footprint polygon.
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "footprint.h"
#include "occupancy_grid.h"

using namespace nav_costmap;

namespace {
std::string tmpdir() {
  const char* t = std::getenv("TMPDIR");
  std::string d = std::string(t ? t : "/tmp") + "/nav_costmap_test";
  std::filesystem::create_directories(d);
  return d;
}
// 3 x 2 P5 pgm: top row (y max) = 0 254 205, bottom row = 254 254 0.
std::string writeMap(const std::string& origin_line) {
  const std::string d = tmpdir();
  std::ofstream pgm(d + "/m.pgm", std::ios::binary);
  pgm << "P5\n# test\n3 2\n255\n";
  const unsigned char px[6] = {0, 254, 205, 254, 254, 0};
  pgm.write(reinterpret_cast<const char*>(px), 6);
  pgm.close();
  std::ofstream y(d + "/m.yaml");
  y << "image: m.pgm\nmode: trinary\nresolution: 0.05\n" << origin_line
    << "\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
  return d + "/m.yaml";
}
const std::vector<std::array<double, 2>> TRACER = {{0.09, 0.20}, {0.09, -0.20}, {-0.31, -0.20}, {-0.31, 0.20}};
}  // namespace

TEST(Map, LoadsTrinaryAndFlipsRows) {
  OccupancyGrid g; std::string err;
  ASSERT_TRUE(loadMapYaml(writeMap("origin: [-1.0, 2.0, 0.0]"), g, err)) << err;
  EXPECT_EQ(g.width, 3); EXPECT_EQ(g.height, 2);
  EXPECT_DOUBLE_EQ(g.resolution, 0.05); EXPECT_DOUBLE_EQ(g.origin_x, -1.0); EXPECT_DOUBLE_EQ(g.origin_y, 2.0);
  // data row 0 = y min = the pgm's last row
  EXPECT_EQ(g.at(0, 0), 0); EXPECT_EQ(g.at(1, 0), 0); EXPECT_EQ(g.at(2, 0), 100);
  EXPECT_EQ(g.at(0, 1), 100); EXPECT_EQ(g.at(1, 1), 0); EXPECT_EQ(g.at(2, 1), -1);
}

TEST(Map, OriginWithoutSpaces) {
  OccupancyGrid g; std::string err;
  ASSERT_TRUE(loadMapYaml(writeMap("origin: [-9.55,-7.2,0.0]"), g, err)) << err;
  EXPECT_DOUBLE_EQ(g.origin_x, -9.55); EXPECT_DOUBLE_EQ(g.origin_y, -7.2);
}

TEST(Map, MissingFileIsAnError) {
  OccupancyGrid g; std::string err;
  EXPECT_FALSE(loadMapYaml("/nonexistent/map.yaml", g, err));
  EXPECT_FALSE(err.empty());
}

TEST(Footprint, TracerRadii) {
  Footprint f(TRACER);
  EXPECT_NEAR(f.inscribedRadius(), 0.09, 1e-9);
  EXPECT_NEAR(f.circumscribedRadius(), std::hypot(0.31, 0.20), 1e-9);
  EXPECT_NEAR(f.circumscribedRadius(), 0.369, 0.001);
}

TEST(Footprint, ContainsRotated) {
  Footprint f(TRACER);
  const Pose2D p{1.0, 2.0, M_PI / 2};  // facing +y: the body extends 0.31 m towards -y
  EXPECT_TRUE(f.contains(p, 1.0, 2.0 - 0.30));
  EXPECT_FALSE(f.contains(p, 1.0, 2.0 + 0.10));
  EXPECT_TRUE(f.contains(p, 1.0 - 0.19, 2.0));   // side half-width 0.20 is along -x now
  EXPECT_FALSE(f.contains(p, 1.0 - 0.21, 2.0));
  EXPECT_NEAR(f.distance(p, 1.0, 2.0 + 0.19), 0.10, 1e-9);
  EXPECT_DOUBLE_EQ(f.distance(p, 1.0, 2.0), 0.0);
}
