#pragma once
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "occupancy_grid.h"

namespace smoothing {
struct Settings {
  nav_costmap::OccupancyGrid map;
  double clearance, trim, step;
  int backtracks;
  size_t max_input, max_output;
};

struct Point {
  double x, y;
};
using Path = std::vector<Point>;
struct Metrics {
  double length = 0, max_turn = 0, sum_squared = 0;
};
struct Result {
  Path path;  // Empty on any failure.
  std::optional<Metrics> before, after;
  size_t kept = 0;
  bool changed = false;
  std::string reason;
};

// Requires settings validated by loadSettings.
Result smooth(const Settings& cfg, const Path& input, bool preserve = false);
}  // namespace smoothing
