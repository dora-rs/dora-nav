#include "costmap_wire.h"

#include <cstring>

namespace nav_costmap {

namespace {
template <typename T> void put(std::string& b, T v) { b.append(reinterpret_cast<const char*>(&v), sizeof v); }
template <typename T> T get(const uint8_t* p) { T v; std::memcpy(&v, p, sizeof v); return v; }
}  // namespace

std::string serializeCostmap(const Costmap2D& c, double stamp) {
  const auto& k = c.costs();
  std::string b;
  b.reserve(kCostmapHeader + k.size());
  put(b, stamp);
  put(b, static_cast<uint32_t>(c.width())); put(b, static_cast<uint32_t>(c.height()));
  put(b, static_cast<float>(c.resolution())); put(b, static_cast<float>(c.originX()));
  put(b, static_cast<float>(c.originY())); put(b, 0.0f);
  b.append(reinterpret_cast<const char*>(k.data()), k.size());
  return b;
}

bool parseCostmap(const uint8_t* p, size_t n, CostmapMsg& out) {
  if (n < kCostmapHeader) return false;
  const uint32_t w = get<uint32_t>(p + 8), h = get<uint32_t>(p + 12);
  if (n - kCostmapHeader != static_cast<size_t>(w) * h) return false;
  out.stamp = get<double>(p); out.w = w; out.h = h;
  out.res = get<float>(p + 16); out.ox = get<float>(p + 20); out.oy = get<float>(p + 24); out.oyaw = get<float>(p + 28);
  out.cells.assign(p + kCostmapHeader, p + n);
  return true;
}

uint64_t hashCosts(const std::vector<uint8_t>& costs) {
  uint64_t h = 0xcbf29ce484222325ULL;
  for (uint8_t v : costs) { h ^= v; h *= 0x100000001b3ULL; }
  return h;
}

}  // namespace nav_costmap
