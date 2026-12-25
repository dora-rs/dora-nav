// GlobalPlanner -- A* on a nav_costmap::Costmap2D with Nav2 NavFn costs: a cell is traversable when its cost is <
// 253 (inscribed / lethal block) and, with unknown_is_lethal, != 255; a start that is not traversable (but not
// lethal) leaves via the nearest traversable cell within goal_tolerance; a step costs its length x (50 + 0.8 x
// cost) (NavFn's neutral cost and factor); 8-connected without corner cutting; heuristic = Euclidean x 50. A
// blocked goal snaps to the nearest traversable cell within goal_tolerance. The path runs from the exact start to
// the exact goal (or the snapped point), collinear cells dropped, resampled every resample_m; no line-of-sight
// shortcuts (they ignore cost). Clearance band (not in NavFn): a step into a cell closer than clearance_radius to
// a lethal cell costs clearance_penalty x its length more -- the band is the cost threshold of that distance on
// the inflation curve.
#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "costmap2d.h"
#include "occupancy_grid.h"
#include "planner_config.h"
#include "pose2d.h"

namespace astar_planner {

using Point = std::array<double, 2>;
struct Zone {
  double xmin, ymin, xmax, ymax, penalty;
};
struct PlanResult {
  bool ok = false;
  std::string reason;
  std::vector<std::array<double, 2>> poses;
  std::vector<size_t> keys;
  double cost = 0;
  size_t access = 0;
};

class GlobalPlanner {
 public:
  GlobalPlanner(PlannerConfig cfg, const nav_costmap::OccupancyGrid& map);
  void onScan(const nav_costmap::Pose2D& robot, const nav_costmap::LaserScan& scan);
  void clearObstacles();
  bool replaceZones(const std::vector<Zone>& zones);
  bool safe(const std::vector<Point>& path, size_t access = 0) const;
  PlanResult plan(const nav_costmap::Pose2D& start, double gx, double gy) const;
  const nav_costmap::Costmap2D& costmap() const { return costmap_; }
  const PlannerConfig& config() const { return cfg_; }

 private:
  bool accessSafe(Point a, Point b) const;
  bool accessCell(Point start, int& x, int& y) const;
  std::vector<bool> unknown_;
  bool traversable(int mx, int my) const;
  bool forbidden(int x, int y) const;
  std::vector<double> extra_;
  PlannerConfig cfg_;
  int clear_cost_ = 256;  // cells with cost >= this (and < 253) are in the clearance band
  nav_costmap::Costmap2D costmap_;
};

}  // namespace astar_planner
