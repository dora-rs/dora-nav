// OccupancyGrid -- a map_server style map: P5 pgm + yaml (image, resolution, origin, negate, occupied_thresh,
// free_thresh). Trinary: p = (255 - v) / 255 (v / 255 when negate), occupied if p > occupied_thresh, free if
// p < free_thresh, unknown otherwise. data[y * width + x], row 0 at the map's smallest y (the pgm is flipped on load).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nav_costmap {

struct OccupancyGrid {
  double resolution = 0.05, origin_x = 0, origin_y = 0;
  int width = 0, height = 0;
  std::vector<int8_t> data;  // 0 free, 100 occupied, -1 unknown
  int8_t& at(int x, int y) { return data[static_cast<size_t>(y) * width + x]; }
  int8_t at(int x, int y) const { return data[static_cast<size_t>(y) * width + x]; }
};

bool loadMapYaml(const std::string& yaml_path, OccupancyGrid& out, std::string& err);

}  // namespace nav_costmap
