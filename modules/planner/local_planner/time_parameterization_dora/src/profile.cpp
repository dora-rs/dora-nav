#include "profile.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace timing {
namespace {
constexpr double pi = 3.14159265358979323846;
double wrap(double angle) { return std::remainder(angle, 2 * pi); }
double distance(XY a, XY b) { return std::hypot(b.x - a.x, b.y - a.y); }
bool within(double value, double upper) {
  return std::isfinite(value) && value <= upper + 1e-9 * (1 + std::abs(upper));
}

std::vector<Point> sample(const std::vector<XY>& path, const Config& c,
                          std::vector<double>& headings) {
  if (path.size() > c.max_input) throw std::invalid_argument("input_budget");
  std::vector<XY> vertices;
  for (auto p : path) {
    if (!(std::abs(p.x) <= 1e6 && std::abs(p.y) <= 1e6))
      throw std::invalid_argument("coordinate");
    if (vertices.empty() || p.x != vertices.back().x ||
        p.y != vertices.back().y)
      vertices.push_back(p);
  }
  if (vertices.size() < 2) throw std::invalid_argument("degenerate");
  // Bound the count in floating point before conversion or output allocation.
  std::vector<std::size_t> divisions;
  std::size_t count = 1;
  for (std::size_t i = 1; i < vertices.size(); ++i) {
    const double length = distance(vertices[i - 1], vertices[i]);
    double n =
        std::max(vertices.size() == 2 ? 2.0 : 1.0, std::ceil(length / c.step));
    if (n > c.max_output - count) throw std::invalid_argument("output_budget");
    divisions.push_back(static_cast<std::size_t>(n));
    count += divisions.back();
  }
  std::vector<Point> out;
  out.reserve(count);
  headings.reserve(count - 1);
  out.push_back({vertices.front(), 0});
  for (std::size_t i = 0; i < divisions.size(); ++i) {
    const auto a = vertices[i], b = vertices[i + 1];
    // Reuse the original edge direction. Subtracting rounded samples at
    // large coordinates can push a right angle past the rejection threshold.
    const double heading = std::atan2(b.y - a.y, b.x - a.x);
    for (std::size_t j = 1; j <= divisions[i]; ++j) {
      const double f = static_cast<double>(j) / divisions[i];
      XY p = j == divisions[i]
                 ? b
                 : XY{a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f};
      const double ds = distance(out.back().pos, p);
      const double s = out.back().s + ds;
      if (ds < 1e-9 || !(s > out.back().s) ||
          std::abs(s - out.back().s - ds) > 1e-7 * ds)
        throw std::invalid_argument("precision");
      out.push_back({p, s});
      headings.push_back(heading);
    }
  }
  return out;
}

double bound(const Point& a, const Point& b) {
  return std::max({std::abs(a.curvature), std::abs(b.curvature),
                   std::abs(wrap(b.yaw - a.yaw)) / (b.s - a.s)});
}

void cap(std::vector<Point>& p, const std::vector<double>& headings,
         const Limits& l) {
  p.front().yaw = headings.front();
  p.back().yaw = headings.back();
  for (std::size_t i = 1; i + 1 < p.size(); ++i) {
    const double incoming = headings[i - 1];
    const double turn = wrap(headings[i] - incoming);
    if (std::abs(turn) > pi / 2 + 1e-10)
      throw std::invalid_argument("sharp_turn");
    p[i].yaw = wrap(incoming + turn / 2);
    p[i].curvature = 2 * turn / (p[i + 1].s - p[i - 1].s);
    p[i].v = l.v;
  }
  p.front().curvature = p[1].curvature;
  p.back().curvature = p[p.size() - 2].curvature;
  for (std::size_t i = 1; i < p.size(); ++i) {
    auto& a = p[i - 1];
    auto& b = p[i];
    const double k = bound(a, b);
    if (k > 0) {
      const double vmax = std::min(l.omega / k, std::sqrt(l.lateral / k));
      a.v = std::min(a.v, vmax);
      b.v = std::min(b.v, vmax);
    }
  }
}

void integrate(std::vector<Point>& p, const Limits& l) {
  for (std::size_t i = 1; i < p.size(); ++i) {
    auto& a = p[i - 1];
    auto& b = p[i];
    const double ds = b.s - a.s;
    if (!(a.v + b.v > 0)) throw std::invalid_argument("infeasible");
    b.t = a.t + 2 * ds / (a.v + b.v);
    const double dt = b.t - a.t;
    if (!(dt > 0 && std::isfinite(b.t)))
      throw std::invalid_argument("precision");
    a.a = (b.v - a.v) / dt;
    const double v = std::max(a.v, b.v), k = bound(a, b);
    if (!within(v, l.v) || std::min(a.v, b.v) < 0 || !within(a.a, l.accel) ||
        !within(-a.a, l.decel) || !within(v * k, l.omega) ||
        !within(v * v * k, l.lateral) ||
        !within(std::abs((a.v + b.v) * dt / 2 - ds), 0.0))
      throw std::invalid_argument("precision");
  }
  if (p.front().v != 0 || p.back().v != 0)
    throw std::invalid_argument("infeasible");
}
}  // namespace

void validate(const Config& c) {
  const auto& l = c.limits;
  for (double value : {l.v, l.accel, l.decel, l.omega, l.lateral, c.step})
    if (!(value >= 1e-6 && value <= 1e3))
      throw std::invalid_argument("limit_range");
  if (c.max_input < 2 || c.max_input > 50000 || c.max_output < 3 ||
      c.max_output > 100000)
    throw std::invalid_argument("point_range");
}

std::vector<Point> plan(const std::vector<XY>& path, const Config& c) {
  validate(c);
  std::vector<double> headings;
  auto p = sample(path, c, headings);
  const auto& l = c.limits;
  cap(p, headings, l);
  // Both passes only lower the envelope. Endpoints start at rest.
  auto reachable = [](const Point& from, Point& to, double rate) {
    to.v = std::min(
        to.v, std::sqrt(from.v * from.v + 2 * rate * std::abs(to.s - from.s)));
  };
  for (std::size_t i = 1; i < p.size(); ++i) reachable(p[i - 1], p[i], l.accel);
  for (std::size_t i = p.size() - 1; i > 0; --i)
    reachable(p[i], p[i - 1], l.decel);
  integrate(p, l);
  return p;
}
}  // namespace timing
