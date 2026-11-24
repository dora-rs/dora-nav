// Costmap wire format (dora output astar_planner/costmap), little-endian:
//   f64 stamp, u32 width, u32 height, f32 resolution, f32 origin_x, f32 origin_y, f32 origin_yaw (= 0)  -> 32 bytes
//   then width*height u8 Nav2 costs (0 free, 1..252 inflated, 253 inscribed, 254 lethal, 255 unknown),
//   row-major, row 0 = smallest y (as Costmap2D::costs()). Total length 32 + width*height.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "costmap2d.h"

namespace nav_costmap {

constexpr size_t kCostmapHeader = 32;

struct CostmapMsg {
  double stamp = 0;
  uint32_t w = 0, h = 0;
  float res = 0, ox = 0, oy = 0, oyaw = 0;
  std::vector<uint8_t> cells;
};

std::string serializeCostmap(const Costmap2D& c, double stamp);
bool parseCostmap(const uint8_t* p, size_t n, CostmapMsg& out);
uint64_t hashCosts(const std::vector<uint8_t>& costs);  // FNV-1a 64

}  // namespace nav_costmap
