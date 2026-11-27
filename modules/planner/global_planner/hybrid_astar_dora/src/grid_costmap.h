// GridCostmap -- a nav_costmap::Costmap2D as the costmap type of the Hybrid-A* core (core/ is duck-typed on it):
// the Nav2 cost constants, cell costs (off the map = lethal) and the core's continuous map coordinates. A point at
// continuous (cx, cy) lies in cell (floor(cx), floor(cy)) -- the cell the core indexes it by -- and is at
// world = origin + c x resolution (exact, not the cell centre: the footprint is checked where the pose really is).
#pragma once

#include "costmap2d.h"

namespace hybrid_astar {

class GridCostmap {
 public:
  static constexpr double UNKNOWN = 255;
  static constexpr double OCCUPIED = 254;
  static constexpr double INSCRIBED = 253;
  static constexpr double FREE = 0;

  explicit GridCostmap(const nav_costmap::Costmap2D& costmap) : c_(&costmap) {}

  unsigned int getSizeInCellsX() const { return static_cast<unsigned int>(c_->width()); }
  unsigned int getSizeInCellsY() const { return static_cast<unsigned int>(c_->height()); }

  double getCost(unsigned int mx, unsigned int my) const {
    if (mx >= getSizeInCellsX() || my >= getSizeInCellsY()) return OCCUPIED;
    return c_->cost(static_cast<int>(mx), static_cast<int>(my));
  }
  // row-major: x = idx % width, y = idx / width (bmegli's example divides by the height; not copied)
  double getCost(unsigned int idx) const {
    const unsigned int w = getSizeInCellsX();
    return getCost(idx % w, idx / w);
  }

  bool worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my) const {
    int x, y;
    if (!c_->worldToMap(wx, wy, x, y)) return false;
    mx = static_cast<unsigned int>(x);
    my = static_cast<unsigned int>(y);
    return true;
  }
  void mapToWorld(double cx, double cy, double& wx, double& wy) const {
    wx = c_->originX() + cx * c_->resolution();
    wy = c_->originY() + cy * c_->resolution();
  }

 private:
  const nav_costmap::Costmap2D* c_;
};

}  // namespace hybrid_astar
