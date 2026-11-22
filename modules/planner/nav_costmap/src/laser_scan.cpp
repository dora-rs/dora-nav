#include "laser_scan.h"

#include <cmath>
#include <cstring>

#include "footprint.h"

namespace nav_costmap {

namespace {
constexpr size_t kHeader = 8 + 4 * 4 + 4;
template <typename T> void put(std::string& b, T v) { b.append(reinterpret_cast<const char*>(&v), sizeof v); }
template <typename T> T get(const uint8_t* p) { T v; std::memcpy(&v, p, sizeof v); return v; }
}  // namespace

std::string serializeScan(const LaserScan& s) {
  std::string b;
  b.reserve(kHeader + 4 * s.ranges.size());
  put(b, s.stamp); put(b, s.angle_min); put(b, s.angle_increment); put(b, s.range_min); put(b, s.range_max);
  put(b, static_cast<uint32_t>(s.ranges.size()));
  b.append(reinterpret_cast<const char*>(s.ranges.data()), 4 * s.ranges.size());
  return b;
}

bool parseScan(const uint8_t* p, size_t n, LaserScan& out) {
  if (n < kHeader) return false;
  const uint32_t k = get<uint32_t>(p + 24);
  if (n != kHeader + 4 * static_cast<size_t>(k)) return false;
  out.stamp = get<double>(p); out.angle_min = get<float>(p + 8); out.angle_increment = get<float>(p + 12);
  out.range_min = get<float>(p + 16); out.range_max = get<float>(p + 20);
  out.ranges.resize(k);
  std::memcpy(out.ranges.data(), p + kHeader, 4 * static_cast<size_t>(k));
  return true;
}

std::vector<std::array<double, 2>> scanToPoints(const LaserScan& s) {
  std::vector<std::array<double, 2>> pts;
  for (size_t i = 0; i < s.ranges.size(); ++i) {
    const float r = s.ranges[i];
    if (!std::isfinite(r) || r < s.range_min || r > s.range_max) continue;
    const double a = s.angle_min + static_cast<double>(i) * s.angle_increment;
    pts.push_back({r * std::cos(a), r * std::sin(a)});
  }
  return pts;
}

int countInPolygon(const LaserScan& s, const Footprint& zone) {
  int n = 0;
  for (const auto& p : scanToPoints(s)) n += zone.containsLocal(p[0], p[1]) ? 1 : 0;
  return n;
}

}  // namespace nav_costmap
