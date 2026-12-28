#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace smoothing {
namespace {
constexpr double pad = 1e-8;
Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
Point operator*(Point a, double s) { return {a.x * s, a.y * s}; }
double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
double norm(Point a) { return std::hypot(a.x, a.y); }
double turn(Point a, Point b, Point c) {
  Point u = b - a, v = c - b;
  return std::atan2(std::abs(u.x * v.y - u.y * v.x), dot(u, v));
}
Metrics measure(const Path& p) {
  Metrics m;
  for (size_t i = 1; i < p.size(); ++i) {
    m.length += norm(p[i] - p[i - 1]);
    if (i > 1) {
      double t = turn(p[i - 2], p[i - 1], p[i]);
      m.max_turn = std::max(m.max_turn, t);
      m.sum_squared += t * t;
    }
  }
  return m;
}

// The offset of a closed cell is two axis-aligned strips plus four disks.
bool crosses(Point a, Point b, Point lo, Point hi) {
  double start = 0, end = 1;
  auto clip = [&](double p, double d, double l, double h) {
    if (d == 0) return l <= p && p <= h;
    double t = (l - p) / d, u = (h - p) / d;
    start = std::max(start, std::min(t, u));
    end = std::min(end, std::max(t, u));
    return start <= end;
  };
  return clip(a.x, b.x - a.x, lo.x, hi.x) && clip(a.y, b.y - a.y, lo.y, hi.y);
}

bool hits(Point a, Point b, Point lo, Point hi, double r) {
  if (crosses(a, b, {lo.x - r, lo.y}, {hi.x + r, hi.y}) ||
      crosses(a, b, {lo.x, lo.y - r}, {hi.x, hi.y + r}))
    return true;
  Point d = b - a;
  double dd = dot(d, d);
  for (double x : {lo.x, hi.x})
    for (double y : {lo.y, hi.y}) {
      Point v = Point{x, y} - a;
      double t = dd > 0 ? std::clamp(dot(v, d) / dd, 0., 1.) : 0.;
      if (norm(v - d * t) <= r) return true;
    }
  return false;
}

struct BudgetExceeded {};
struct Checker {
  const nav_costmap::OccupancyGrid& map;
  double radius;
  size_t remaining = 20000000;

  bool safe(Point a, Point b) {
    const double s = map.resolution;
    const Point origin{map.origin_x, map.origin_y};
    a = a - origin;
    b = b - origin;
    Point lo{std::min(a.x, b.x) - radius, std::min(a.y, b.y) - radius};
    Point hi{std::max(a.x, b.x) + radius, std::max(a.y, b.y) + radius};
    if (lo.x <= 0 || lo.y <= 0 || hi.x >= map.width * s ||
        hi.y >= map.height * s)
      return false;

    // Include both sides of grid lines, even at exact multiples of s.
    int left = std::max(0, int(lo.x / s) - 1),
        right = std::min(map.width - 1, int(hi.x / s));
    int bottom = std::max(0, int(lo.y / s) - 1),
        top = std::min(map.height - 1, int(hi.y / s));
    size_t cells = size_t(right - left + 1) * (top - bottom + 1);
    if (cells > remaining) throw BudgetExceeded{};
    remaining -= cells;
    for (int y = bottom; y <= top; ++y)
      for (int x = left; x <= right; ++x) {
        if (map.at(x, y) != 0 &&
            hits(a, b, {x * s, y * s}, {(x + 1) * s, (y + 1) * s}, radius))
          return false;
      }
    return true;
  }

  bool safe(const Path& p) {
    for (size_t i = 1; i < p.size(); ++i)
      if (!safe(p[i - 1], p[i])) return false;
    return true;
  }
};

void line(Path& out, Point b, const Settings& cfg) {
  Point a = out.back();
  const double count = std::max(1., std::ceil(norm(b - a) / cfg.step));
  if (count > cfg.max_output - out.size()) throw BudgetExceeded{};
  const int n = static_cast<int>(count);
  for (int i = 1; i < n; ++i) out.push_back(a + (b - a) * (double(i) / n));
  out.push_back(b);
}

// Check the incoming join, all chords and the remaining original edge.
// The next corner may shorten that edge but cannot overlap this trim.
bool roundCorner(Path& out, Point a, Point b, Point c, const Settings& cfg,
                 Checker& check) {
  double ab = norm(a - b), bc = norm(c - b);
  double trim = std::min({cfg.trim, .45 * ab, .45 * bc});
  for (int retry = 0; retry <= cfg.backtracks && trim >= 1e-7;
       ++retry, trim *= .5) {
    Point p = b + (a - b) * (trim / ab), q = b + (c - b) * (trim / bc);
    // |B'(t)| <= 2*trim. Even short corners need an interior sample.
    int n = std::max(2, int(std::ceil(2 * trim / cfg.step)));
    if (size_t(n) >= cfg.max_output - out.size()) throw BudgetExceeded{};
    Path curve{p};
    for (int i = 1; i < n; ++i) {
      double t = double(i) / n;
      curve.push_back(b + (p - b) * ((1 - t) * (1 - t)) + (q - b) * (t * t));
    }
    curve.push_back(q);
    if (check.safe(out.back(), p) && check.safe(curve) && check.safe(q, c)) {
      line(out, p, cfg);
      if (size_t(n) > cfg.max_output - out.size()) throw BudgetExceeded{};
      out.insert(out.end(), curve.begin() + 1, curve.end());
      return true;
    }
  }
  return false;
}

void compute(const Settings& cfg, const Path& input, Result& result, bool preserve) {
  if (input.size() > cfg.max_input) {
    result.reason = "too_many_points";
    return;
  }
  Path raw;
  for (Point p : input) {
    if (!(std::abs(p.x) <= 1e6 && std::abs(p.y) <= 1e6)) {
      result.reason = "invalid_point";
      return;
    }
    if (raw.empty() || p.x != raw.back().x || p.y != raw.back().y)
      raw.push_back(p);
  }
  if (raw.size() < 2) {
    result.reason = "too_few_points";
    return;
  }
  result.before = measure(raw);
  Checker check{cfg.map, cfg.clearance + pad};
  if (!check.safe(raw)) {
    result.reason = "unsafe_input";
    return;
  }

  if (preserve) {
    if (input.size() > cfg.max_output) throw BudgetExceeded{};
    result.after = result.before;
    result.path = input;
    result.reason = "validated";
    return;
  }

  Path vertices;
  for (Point p : raw) {
    size_t n = vertices.size();
    if (n >= 2 && turn(vertices[n - 2], vertices.back(), p) <= 1e-12)
      vertices.back() = p;
    else
      vertices.push_back(p);
  }
  Path out{vertices.front()};
  bool rounded = false;
  for (size_t i = 1; i + 1 < vertices.size(); ++i) {
    Point a = vertices[i - 1], b = vertices[i], c = vertices[i + 1];
    // Preserve extremely short edges and near reversals verbatim.
    if (turn(a, b, c) < 3.13 && std::min(norm(a - b), norm(c - b)) >= 1e-6) {
      if (roundCorner(out, a, b, c, cfg, check)) {
        rounded = true;
        continue;
      }
      ++result.kept;
    }
    line(out, b, cfg);
  }
  line(out, vertices.back(), cfg);
  if (!check.safe(out)) {
    result.reason = "unsafe_output";
    return;
  }
  Metrics after = measure(out);
  if (vertices.size() > 2 &&
      (!rounded || after.sum_squared >= result.before->sum_squared ||
       after.max_turn > result.before->max_turn + 1e-8)) {
    result.reason = "no_safe_improvement";
    return;
  }
  result.after = after;
  result.path = std::move(out);
  result.changed = rounded;
  result.reason = rounded ? "smoothed" : "already_straight";
}
}  // namespace

Result smooth(const Settings& cfg, const Path& input, bool preserve) {
  Result result;
  try {
    compute(cfg, input, result, preserve);
  } catch (const BudgetExceeded&) {
    result.reason = "budget_exceeded";
  }
  return result;
}
}  // namespace smoothing
