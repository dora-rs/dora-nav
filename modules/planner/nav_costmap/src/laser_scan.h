// LaserScan and its binary wire format (little endian): f64 stamp, f32 angle_min, f32 angle_increment, f32 range_min,
// f32 range_max, u32 n, n x f32 ranges. Frame base_footprint; ranges[i] is at angle_min + i * angle_increment
// (0 = +x, counter-clockwise); no return = +inf.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace nav_costmap {

class Footprint;

struct LaserScan {
  double stamp = 0;
  float angle_min = 0, angle_increment = 0, range_min = 0, range_max = 0;
  std::vector<float> ranges;
};

std::string serializeScan(const LaserScan& s);
bool parseScan(const uint8_t* p, size_t n, LaserScan& out);
// Points (x, y) in the scan frame of every finite range within [range_min, range_max].
std::vector<std::array<double, 2>> scanToPoints(const LaserScan& s);
// Scan points inside a polygon given in the scan (base) frame.
int countInPolygon(const LaserScan& s, const Footprint& zone);

}  // namespace nav_costmap
