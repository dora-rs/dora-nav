#pragma once
#include <cstddef>
#include <vector>

namespace timing {
struct Limits {
  double v, accel, decel, omega, lateral;
};
struct Config {
  Limits limits;
  double step;
  std::size_t max_input, max_output;
};
struct XY {
  double x, y;
};
struct Point {
  XY pos;
  double s, yaw = 0, curvature = 0, v = 0, a = 0, t = 0;
};

void validate(const Config& config);
// Throws std::invalid_argument with a stable reason on rejected paths.
std::vector<Point> plan(const std::vector<XY>& path, const Config& config);
}  // namespace timing
