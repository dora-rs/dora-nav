// Costmap2D -- Nav2 cost semantics on one grid: 0 free, 1..252 inflated, 253 inscribed, 254 lethal, 255 unknown.
// Lethal = static occupied cells + obstacle marks from scans. Inflation (Nav2 InflationLayer): cell-centre distance d to
// the nearest lethal cell; d <= inscribed_radius -> 253, d <= inflation_radius -> 252 * exp(-cost_scaling * (d -
// inscribed_radius)) (truncated), else 0. Unknown cells do not inflate and stay 255 unless
// within the inscribed radius of a lethal cell (then 253, as Nav2's InflationLayer). Obstacle layer (Nav2
// ObstacleLayer with a LaserScan source): a finite hit within obstacle_max_range is marked; the cells on the ray
// before the hit (up to raytrace_max_range) lose their marks; static cells are never cleared.
#pragma once

#include <cstdint>
#include <vector>

#include "laser_scan.h"
#include "occupancy_grid.h"
#include "pose2d.h"

namespace nav_costmap {

struct InflationParams { double inflation_radius = 0.55, cost_scaling = 3.0, inscribed_radius = 0.09; };
struct ObstacleParams { double obstacle_max_range = 3.5, raytrace_max_range = 4.0; };

constexpr uint8_t kFree = 0, kInscribed = 253, kLethal = 254, kUnknown = 255;

class Costmap2D {
 public:
  Costmap2D(const OccupancyGrid& static_map, InflationParams p);
  void updateObstacles(const Pose2D& robot, const LaserScan& scan, const ObstacleParams& op);
  void clearObstacles();
  uint8_t cost(int mx, int my) const { return cost_[static_cast<size_t>(my) * w_ + mx]; }
  bool worldToMap(double wx, double wy, int& mx, int& my) const;
  void mapToWorld(int mx, int my, double& wx, double& wy) const;
  int width() const { return w_; }
  int height() const { return h_; }
  double resolution() const { return res_; }
  double originX() const { return ox_; }
  double originY() const { return oy_; }
  const std::vector<uint8_t>& costs() const { return cost_; }  // row-major, row 0 = smallest y

 private:
  void inflate();
  int w_, h_;
  double res_, ox_, oy_;
  InflationParams p_;
  std::vector<uint8_t> static_;  // 0 free, kLethal occupied, kUnknown unknown
  std::vector<uint8_t> marks_;   // obstacle layer marks
  std::vector<uint8_t> cost_;
};

}  // namespace nav_costmap
