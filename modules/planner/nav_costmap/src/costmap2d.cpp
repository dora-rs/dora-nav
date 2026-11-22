#include "costmap2d.h"

#include <algorithm>
#include <cmath>

namespace nav_costmap {

Costmap2D::Costmap2D(const OccupancyGrid& m, InflationParams p)
    : w_(m.width), h_(m.height), res_(m.resolution), ox_(m.origin_x), oy_(m.origin_y), p_(p) {
  const size_t n = static_cast<size_t>(w_) * h_;
  static_.assign(n, kFree); marks_.assign(n, 0); cost_.assign(n, kFree);
  for (size_t i = 0; i < n; ++i) static_[i] = m.data[i] == 100 ? kLethal : m.data[i] < 0 ? kUnknown : kFree;
  inflate();
}

bool Costmap2D::worldToMap(double wx, double wy, int& mx, int& my) const {
  mx = static_cast<int>(std::floor((wx - ox_) / res_));
  my = static_cast<int>(std::floor((wy - oy_) / res_));
  return mx >= 0 && my >= 0 && mx < w_ && my < h_;
}

void Costmap2D::mapToWorld(int mx, int my, double& wx, double& wy) const {
  wx = ox_ + (mx + 0.5) * res_; wy = oy_ + (my + 0.5) * res_;
}

void Costmap2D::clearObstacles() { std::fill(marks_.begin(), marks_.end(), 0); inflate(); }

void Costmap2D::updateObstacles(const Pose2D& robot, const LaserScan& scan, const ObstacleParams& op) {
  int rx, ry;
  if (!worldToMap(robot.x, robot.y, rx, ry)) return;
  const double c = std::cos(robot.yaw), s = std::sin(robot.yaw);
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) continue;
    const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    // clear along the ray (Bresenham), up to the hit or raytrace_max_range, not including the hit cell
    const double rc = std::min(r, op.raytrace_max_range);
    const double ex = robot.x + rc * (c * std::cos(a) - s * std::sin(a)), ey = robot.y + rc * (s * std::cos(a) + c * std::sin(a));
    int x1 = static_cast<int>(std::floor((ex - ox_) / res_)), y1 = static_cast<int>(std::floor((ey - oy_) / res_));
    int x = rx, y = ry;
    const int dx = std::abs(x1 - x), dy = -std::abs(y1 - y), sx = x < x1 ? 1 : -1, sy = y < y1 ? 1 : -1;
    int err = dx + dy;
    while (!(x == x1 && y == y1)) {
      if (x >= 0 && y >= 0 && x < w_ && y < h_) marks_[static_cast<size_t>(y) * w_ + x] = 0;
      const int e2 = 2 * err;
      if (e2 >= dy) { err += dy; x += sx; }
      if (e2 <= dx) { err += dx; y += sy; }
    }
    if (r <= op.obstacle_max_range) {
      const double hx = robot.x + r * (c * std::cos(a) - s * std::sin(a)), hy = robot.y + r * (s * std::cos(a) + c * std::sin(a));
      int mx, my;
      if (worldToMap(hx, hy, mx, my)) marks_[static_cast<size_t>(my) * w_ + mx] = 1;
    }
  }
  inflate();
}

void Costmap2D::inflate() {
  const size_t n = static_cast<size_t>(w_) * h_;
  std::vector<uint8_t> infl(n, kFree);
  const int R = static_cast<int>(std::ceil(p_.inflation_radius / res_));
  // kernel of costs by cell offset (cell-centre distance), as Nav2's cached inflation costs
  std::vector<uint8_t> ker(static_cast<size_t>(2 * R + 1) * (2 * R + 1), kFree);
  for (int dy = -R; dy <= R; ++dy)
    for (int dx = -R; dx <= R; ++dx) {
      const double d = std::hypot(dx, dy) * res_;
      uint8_t v = kFree;
      if (dx == 0 && dy == 0) v = kLethal;
      else if (d <= p_.inscribed_radius) v = kInscribed;
      else if (d <= p_.inflation_radius) v = static_cast<uint8_t>((kInscribed - 1) * std::exp(-p_.cost_scaling * (d - p_.inscribed_radius)));
      ker[static_cast<size_t>(dy + R) * (2 * R + 1) + (dx + R)] = v;
    }
  for (int y = 0; y < h_; ++y)
    for (int x = 0; x < w_; ++x) {
      const size_t i = static_cast<size_t>(y) * w_ + x;
      if (static_[i] != kLethal && !marks_[i]) continue;
      for (int dy = -R; dy <= R; ++dy) {
        const int yy = y + dy;
        if (yy < 0 || yy >= h_) continue;
        for (int dx = -R; dx <= R; ++dx) {
          const int xx = x + dx;
          if (xx < 0 || xx >= w_) continue;
          uint8_t& o = infl[static_cast<size_t>(yy) * w_ + xx];
          o = std::max(o, ker[static_cast<size_t>(dy + R) * (2 * R + 1) + (dx + R)]);
        }
      }
    }
  for (size_t i = 0; i < n; ++i) {
    if (static_[i] == kLethal || marks_[i]) cost_[i] = kLethal;
    else if (static_[i] == kUnknown) cost_[i] = infl[i] >= kInscribed ? infl[i] : kUnknown;  // Nav2: only >= 253 overrides
    else cost_[i] = infl[i];
  }
}

}  // namespace nav_costmap
