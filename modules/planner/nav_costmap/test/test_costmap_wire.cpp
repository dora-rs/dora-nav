// Costmap wire format: 32-byte little-endian header + width*height Nav2 cost bytes, row 0 = smallest y.
#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>

#include <gtest/gtest.h>

#include "costmap2d.h"
#include "costmap_wire.h"

using namespace nav_costmap;

namespace {
OccupancyGrid grid43() {
  OccupancyGrid g; g.resolution = 0.05; g.origin_x = -1.5; g.origin_y = 2.25; g.width = 4; g.height = 3;
  g.data.assign(12, 0);
  return g;
}
InflationParams params() { InflationParams p; p.inflation_radius = 0.55; p.cost_scaling = 3.0; p.inscribed_radius = 0.09; return p; }
const uint8_t* bytes(const std::string& s) { return reinterpret_cast<const uint8_t*>(s.data()); }
}  // namespace

TEST(CostmapWire, RoundTrip) {
  auto g = grid43(); g.at(1, 2) = 100; g.at(3, 0) = -1;
  Costmap2D c(g, params());
  const std::string b = serializeCostmap(c, 12.5);
  ASSERT_EQ(b.size(), kCostmapHeader + 12);
  CostmapMsg m;
  ASSERT_TRUE(parseCostmap(bytes(b), b.size(), m));
  EXPECT_EQ(m.stamp, 12.5);
  EXPECT_EQ(m.w, 4u); EXPECT_EQ(m.h, 3u);
  EXPECT_FLOAT_EQ(m.res, 0.05f); EXPECT_FLOAT_EQ(m.ox, -1.5f); EXPECT_FLOAT_EQ(m.oy, 2.25f); EXPECT_EQ(m.oyaw, 0.0f);
  EXPECT_EQ(m.cells, c.costs());
}

TEST(CostmapWire, RejectsBadLength) {
  Costmap2D c(grid43(), params());
  const std::string b = serializeCostmap(c, 0);
  CostmapMsg m;
  EXPECT_TRUE(parseCostmap(bytes(b), b.size(), m));
  EXPECT_FALSE(parseCostmap(bytes(b), b.size() - 1, m));       // truncated
  EXPECT_FALSE(parseCostmap(bytes(b), kCostmapHeader - 1, m));  // shorter than the header
  std::string bad = b; const uint32_t w = 5; std::memcpy(&bad[8], &w, 4);  // header says 5x3, payload is 4x3
  EXPECT_FALSE(parseCostmap(bytes(bad), bad.size(), m));
}

TEST(CostmapWire, RowZeroIsMinY) {
  auto g = grid43(); g.at(2, 0) = 100;  // row 0 of the grid = smallest y
  Costmap2D c(g, params());
  const std::string b = serializeCostmap(c, 0);
  EXPECT_EQ(static_cast<uint8_t>(b[kCostmapHeader + 2]), kLethal);  // first row, column 2
  EXPECT_EQ(static_cast<uint8_t>(b[kCostmapHeader + 2 + 4]), kInscribed);  // the row above is next to it
  EXPECT_NE(static_cast<uint8_t>(b[b.size() - 2]), kLethal);
}

TEST(CostmapWire, HashChangesWithCostsAndIsStable) {
  Costmap2D a(grid43(), params());
  auto g = grid43(); g.at(0, 0) = 100;
  Costmap2D b(g, params());
  EXPECT_EQ(hashCosts(a.costs()), hashCosts(a.costs()));
  EXPECT_NE(hashCosts(a.costs()), hashCosts(b.costs()));
  EXPECT_EQ(hashCosts({}), 0xcbf29ce484222325ULL);  // FNV-1a 64 offset basis
}

TEST(CostmapWire, EncodeAndHashIsCheapAt187x208) {
  OccupancyGrid g; g.resolution = 0.05; g.width = 187; g.height = 208; g.data.assign(187u * 208u, 0);
  for (int i = 0; i < 187; ++i) { g.at(i, 0) = 100; g.at(i, 207) = 100; }
  Costmap2D c(g, params());
  double best = 1e9;
  for (int rep = 0; rep < 20; ++rep) {
    const auto t0 = std::chrono::steady_clock::now();
    const uint64_t h = hashCosts(c.costs());
    const std::string b = serializeCostmap(c, 1.0);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ASSERT_EQ(b.size(), kCostmapHeader + 187u * 208u);
    ASSERT_NE(h, 0u);
    best = std::min(best, ms);
  }
  std::cout << "[ timing  ] hash + encode 187x208: " << best << " ms (best of 20)\n";
  EXPECT_LT(best, 2.0);
}
