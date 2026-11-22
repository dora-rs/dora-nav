// Footprint -- the robot outline as a polygon in the base frame (base_footprint = the turning centre for the Tracer).
#pragma once

#include <array>
#include <vector>

#include "pose2d.h"

namespace nav_costmap {

class Footprint {
 public:
  explicit Footprint(std::vector<std::array<double, 2>> poly);
  double inscribedRadius() const;      // origin to the nearest edge
  double circumscribedRadius() const;  // origin to the farthest vertex
  bool contains(const Pose2D& robot, double wx, double wy) const;   // world point strictly inside the outline
  double distance(const Pose2D& robot, double wx, double wy) const;  // 0 inside, else to the nearest edge
  bool containsLocal(double bx, double by) const;
  double distanceLocal(double bx, double by) const;
  const std::vector<std::array<double, 2>>& polygon() const { return poly_; }

 private:
  double distanceToEdges(double bx, double by) const;
  std::vector<std::array<double, 2>> poly_;
};

}  // namespace nav_costmap
