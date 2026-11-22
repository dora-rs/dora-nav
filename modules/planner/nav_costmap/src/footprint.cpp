#include "footprint.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nav_costmap {

namespace {
double segDist(double px, double py, double ax, double ay, double bx, double by) {
  const double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
  double t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(px - (ax + t * dx), py - (ay + t * dy));
}
}  // namespace

Footprint::Footprint(std::vector<std::array<double, 2>> poly) : poly_(std::move(poly)) {}

double Footprint::inscribedRadius() const { return distanceToEdges(0, 0); }

double Footprint::circumscribedRadius() const {
  double r = 0;
  for (const auto& v : poly_) r = std::max(r, std::hypot(v[0], v[1]));
  return r;
}

double Footprint::distanceToEdges(double bx, double by) const {
  double d = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < poly_.size(); ++i) {
    const auto& a = poly_[i]; const auto& b = poly_[(i + 1) % poly_.size()];
    d = std::min(d, segDist(bx, by, a[0], a[1], b[0], b[1]));
  }
  return d;
}

bool Footprint::containsLocal(double bx, double by) const {  // even-odd ray casting
  bool in = false;
  for (size_t i = 0, j = poly_.size() - 1; i < poly_.size(); j = i++) {
    const auto& a = poly_[i]; const auto& b = poly_[j];
    if ((a[1] > by) != (b[1] > by) && bx < (b[0] - a[0]) * (by - a[1]) / (b[1] - a[1]) + a[0]) in = !in;
  }
  return in;
}

double Footprint::distanceLocal(double bx, double by) const { return containsLocal(bx, by) ? 0.0 : distanceToEdges(bx, by); }

namespace {
void toLocal(const Pose2D& r, double wx, double wy, double& bx, double& by) {
  const double c = std::cos(r.yaw), s = std::sin(r.yaw), dx = wx - r.x, dy = wy - r.y;
  bx = c * dx + s * dy; by = -s * dx + c * dy;
}
}  // namespace

bool Footprint::contains(const Pose2D& robot, double wx, double wy) const {
  double bx, by; toLocal(robot, wx, wy, bx, by);
  return containsLocal(bx, by);
}

double Footprint::distance(const Pose2D& robot, double wx, double wy) const {
  double bx, by; toLocal(robot, wx, wy, bx, by);
  return distanceLocal(bx, by);
}

}  // namespace nav_costmap
