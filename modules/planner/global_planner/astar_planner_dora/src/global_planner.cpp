#include "global_planner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <tuple>

namespace astar_planner {

using nav_costmap::kInscribed;
using nav_costmap::kLethal;
using nav_costmap::kUnknown;

namespace {
nav_costmap::InflationParams inflation(const PlannerConfig& c) {
  nav_costmap::InflationParams p;
  p.inflation_radius = c.inflation_radius;
  p.cost_scaling = c.cost_scaling;
  p.inscribed_radius = c.inscribedRadius();
  return p;
}
constexpr double kNeutral = 50.0, kFactor = 0.8;  // NavFn COST_NEUTRAL, COST_FACTOR

std::vector<std::array<double, 2>> dropCollinear(const std::vector<std::array<double, 2>>& p) {
  if (p.size() < 3) return p;
  std::vector<std::array<double, 2>> out{p.front()};
  for (size_t i = 1; i + 1 < p.size(); ++i) {
    const double ax = p[i][0] - out.back()[0], ay = p[i][1] - out.back()[1];
    const double bx = p[i + 1][0] - p[i][0], by = p[i + 1][1] - p[i][1];
    if (std::fabs(ax * by - ay * bx) > 1e-9 || ax * bx + ay * by < 0) out.push_back(p[i]);
  }
  out.push_back(p.back());
  return out;
}

std::vector<std::array<double, 2>> resample(const std::vector<std::array<double, 2>>& p, double step) {
  if (step <= 0 || p.size() < 2) return p;
  std::vector<std::array<double, 2>> out{p.front()};
  double carry = 0;  // distance travelled since the last emitted point
  for (size_t i = 1; i < p.size(); ++i) {
    const double dx = p[i][0] - p[i - 1][0], dy = p[i][1] - p[i - 1][1], len = std::hypot(dx, dy);
    double s = step - carry;
    while (s < len - 1e-9) {
      out.push_back({p[i - 1][0] + dx * s / len, p[i - 1][1] + dy * s / len});
      s += step;
    }
    carry = len - (s - step);
  }
  const auto& last = p.back();
  if (std::hypot(out.back()[0] - last[0], out.back()[1] - last[1]) > 1e-9) out.push_back(last);
  return out;
}
}  // namespace

GlobalPlanner::GlobalPlanner(PlannerConfig cfg, const nav_costmap::OccupancyGrid& map)
    : cfg_(std::move(cfg)), costmap_(map, inflation(cfg_)) {
  if (cfg_.v2 && cfg_.unknown_is_lethal) {
    // Inflation can mask unknown cells as inscribed.
    unknown_.reserve(map.data.size());
    for (auto value : map.data) unknown_.push_back(value < 0);
  }
  const double r_in = cfg_.inscribedRadius();
  if (cfg_.clearance_radius > 0 && cfg_.clearance_penalty > 0) {
    clear_cost_ =
        cfg_.clearance_radius <= r_in ? kInscribed
        : cfg_.clearance_radius <= cfg_.inflation_radius
            ? static_cast<int>((kInscribed - 1) * std::exp(-cfg_.cost_scaling * (cfg_.clearance_radius - r_in)))
            : 1;  // beyond the inflation radius: any inflated cell is in the band
  }
}

void GlobalPlanner::onScan(const nav_costmap::Pose2D& robot, const nav_costmap::LaserScan& scan) {
  costmap_.updateObstacles(robot, scan, cfg_.obstacle);
}

void GlobalPlanner::clearObstacles() { costmap_.clearObstacles(); }

// Negative cells are hard exclusions. Keep this layer separate from scan ray clearing.
bool GlobalPlanner::replaceZones(const std::vector<Zone>& zones) {
  const int w = costmap_.width(), h = costmap_.height();
  std::vector<double> next(w * h);
  for (auto z : zones) {
    const double pad = z.penalty < 0 ? cfg_.inscribedRadius() + costmap_.resolution() / 2 : 0;
    auto range = [&](double a, double b, double origin, int count) {
      auto index = [&](double p) { return (int)std::clamp(p, 0., double(count)); };
      return std::make_pair(index(std::ceil((a - pad - origin) / costmap_.resolution() - .5 - 1e-9)),
                            index(std::floor((b + pad - origin) / costmap_.resolution() - .5 + 1e-9) + 1));
    };
    auto xs = range(z.xmin, z.xmax, costmap_.originX(), w), ys = range(z.ymin, z.ymax, costmap_.originY(), h);
    for (int y = ys.first; y < ys.second; y++)
      for (int x = xs.first; x < xs.second; x++) {
        auto& v = next[y * w + x];
        if (v >= 0) v = z.penalty < 0 ? -1 : v + z.penalty;
      }
  }
  if (next == extra_ || (extra_.empty() && std::all_of(next.begin(), next.end(), [](double d) { return d == 0; })))
    return false;
  extra_.swap(next);
  return true;
}
bool GlobalPlanner::forbidden(int x, int y) const {
  return !extra_.empty() && extra_[y * costmap_.width() + x] < 0;
}

// A straight escape can relax only the initial inscribed band. Closed
// intervals include both neighbours at an edge and all four at a vertex.
bool GlobalPlanner::accessSafe(Point a, Point b) const {
  const double res = costmap_.resolution(), radius = cfg_.inscribedRadius() / res;
  for (auto p : {&a, &b}) {
    (*p)[0] = ((*p)[0] - costmap_.originX()) / res;
    (*p)[1] = ((*p)[1] - costmap_.originY()) / res;
  }
  double dx = b[0] - a[0], dy = b[1] - a[1], len2 = dx * dx + dy * dy;
  if (len2 == 0) return false;
  constexpr double eps = 1e-8;
  auto clip = [](double p, double d, int cell, double& lo, double& hi) {
    if (d == 0) return p >= cell - eps && p <= cell + 1 + eps;
    double l = (cell - p) / d, h = (cell + 1 - p) / d;
    lo = std::max(lo, std::min(l, h));
    hi = std::min(hi, std::max(l, h));
    return lo <= hi + eps;
  };
  double first_free = 1, last_band = 0;
  // The minimum distance to any lethal centre may never fall below
  // the initial clearance (capped at the inscribed radius).
  double initial = radius * radius, minimum = initial;
  // Require a common escape half-space. Opposing obstacles cannot
  // authorize a shortcut across two overlapping inflation bands.
  bool outward_x = true, outward_y = true;
  int pad = static_cast<int>(std::ceil(radius)) + 1;
  int x0 = std::floor(std::min(a[0], b[0])), x1 = std::floor(std::max(a[0], b[0]));
  int y0 = std::floor(std::min(a[1], b[1])), y1 = std::floor(std::max(a[1], b[1]));
  int w = costmap_.width(), h = costmap_.height();
  for (int y = y0 - pad; y <= y1 + pad; y++)
    for (int x = x0 - pad; x <= x1 + pad; x++) {
      bool outside = x < 0 || y < 0 || x >= w || y >= h;
      double lo = 0, hi = 1;
      if (clip(a[0], dx, x, lo, hi) && clip(a[1], dy, y, lo, hi)) {
        if (outside || forbidden(x, y) || costmap_.cost(x, y) == kLethal ||
            (!unknown_.empty() && unknown_[y * w + x]))
          return false;
        if (costmap_.cost(x, y) == kInscribed)
          last_band = std::max(last_band, hi);
        else
          first_free = std::min(first_free, lo);
      }
      if (!outside && costmap_.cost(x, y) == kLethal) {
        double u = x + .5 - a[0], v = y + .5 - a[1];
        initial = std::min(initial, u * u + v * v);
        double t = std::clamp((u * dx + v * dy) / len2, 0., 1.);
        double nearest = std::hypot(u - t * dx, v - t * dy);
        if (nearest <= radius + eps) {
          outward_x &= u * dx < -eps;
          outward_y &= v * dy < -eps;
        }
        minimum = std::min(minimum, nearest * nearest);
      }
    }
  return (outward_x || outward_y) && last_band <= first_free + eps && minimum + eps >= initial;
}

bool GlobalPlanner::accessCell(Point start, int& sx, int& sy) const {
  const double res = costmap_.resolution();
  if (cfg_.goal_tolerance == 0 || (!unknown_.empty() && unknown_[sy * costmap_.width() + sx])) return false;
  const double limit = std::min(cfg_.goal_tolerance, 2 * cfg_.inscribedRadius() + 2 * res);
  int r = std::ceil(limit / res);
  std::vector<std::tuple<double, int, int>> choices;
  for (int y = sy - r; y <= sy + r; ++y)
    for (int x = sx - r; x <= sx + r; ++x) {
      if (!traversable(x, y)) continue;
      Point p;
      costmap_.mapToWorld(x, y, p[0], p[1]);
      double d = std::hypot(start[0] - p[0], start[1] - p[1]);
      if (d <= limit) choices.emplace_back(d, y, x);
    }
  std::sort(choices.begin(), choices.end());
  // Bound work on pathological maps, fail closed if the proof is too expensive.
  size_t budget = 16000000;
  for (auto [d, y, x] : choices) {
    size_t side = std::ceil(d / res) + 2 * std::ceil(cfg_.inscribedRadius() / res) + 6;
    if (side * side > budget) return false;
    budget -= side * side;
    Point p;
    costmap_.mapToWorld(x, y, p[0], p[1]);
    if (accessSafe(start, p)) {
      sx = x;
      sy = y;
      return true;
    }
  }
  return false;
}

// Intersect each closed column strip, then visit its entire closed row interval.
// Include both neighbours at a grid edge and all four at a vertex.
bool GlobalPlanner::safe(const std::vector<Point>& path, size_t access) const {
  if (access >= path.size()) return false;
  if (access) {
    const auto& a = path.front();
    const auto& b = path[access];
    if (!accessSafe(a, b)) return false;
    // Resampling may only subdivide the certified segment.
    for (size_t i = 1; i < access; i++) {
      double u = double(i) / access;
      for (int k = 0; k < 2; k++)
        if (std::abs(path[i][k] - (a[k] + u * (b[k] - a[k]))) > 1e-9) return false;
    }
  }
  constexpr double eps = 1e-8;
  auto grid = [&](Point p) {
    return Point{(p[0] - costmap_.originX()) / costmap_.resolution(),
                 (p[1] - costmap_.originY()) / costmap_.resolution()};
  };
  for (size_t i = access; i < path.size(); ++i) {
    auto a = grid(path[i > access ? i - 1 : access]), b = grid(path[i]);
    if (a[0] > b[0]) std::swap(a, b);
    for (int x = std::floor(a[0] - eps); x <= std::floor(b[0] + eps); x++) {
      auto at = [&](int edge) { return a[1] + (b[1] - a[1]) * std::clamp((edge - a[0]) / (b[0] - a[0]), 0., 1.); };
      double lo = a[1], hi = b[1];
      if (b[0] - a[0] > eps) {
        lo = at(x);
        hi = at(x + 1);
      }
      if (lo > hi) std::swap(lo, hi);
      for (int y = std::floor(lo - eps); y <= std::floor(hi + eps); y++)
        if (!traversable(x, y)) return false;
    }
  }
  return !path.empty();
}

bool GlobalPlanner::traversable(int mx, int my) const {
  if (mx < 0 || my < 0 || mx >= costmap_.width() || my >= costmap_.height()) return false;
  if (forbidden(mx, my)) return false;
  const uint8_t c = costmap_.cost(mx, my);
  if (c == kUnknown) return !cfg_.unknown_is_lethal;
  return c < kInscribed;
}

PlanResult GlobalPlanner::plan(const nav_costmap::Pose2D& start, double gx, double gy) const {
  PlanResult r;
  auto finite = [](double x) { return std::abs(x) <= 2e6; };
  if (!finite(start.x) || !finite(start.y) || !finite(gx) || !finite(gy)) {
    r.reason = "invalid_input";
    return r;
  }
  // Bound conversion to signed cell indices even for far-off-map input.
  auto inside = [&](double x, double y) {
    return x >= costmap_.originX() && x < costmap_.originX() + costmap_.width() * costmap_.resolution() &&
           y >= costmap_.originY() && y < costmap_.originY() + costmap_.height() * costmap_.resolution();
  };
  int sx, sy, tx, ty;
  if (!inside(start.x, start.y) || !costmap_.worldToMap(start.x, start.y, sx, sy)) {
    r.reason = "start_off_map";
    return r;
  }
  if (forbidden(sx, sy)) {
    r.reason = "start_blocked";
    return r;
  }
  if (costmap_.cost(sx, sy) == kLethal) {
    r.reason = "start_in_lethal";
    return r;
  }
  if (!inside(gx, gy) || !costmap_.worldToMap(gx, gy, tx, ty)) {
    r.reason = "goal_off_map";
    return r;
  }
  if (forbidden(tx, ty)) {
    r.reason = "goal_blocked";
    return r;
  }
  // nearest traversable cell within goal_tolerance of (px, py) (cell cx, cy), or false
  auto snap = [&](double px, double py, int& cx, int& cy) {
    const int R = static_cast<int>(std::ceil(cfg_.goal_tolerance / costmap_.resolution()));
    double best = std::numeric_limits<double>::infinity();
    int bx = -1, by = -1;
    for (int y = cy - R; y <= cy + R; ++y)
      for (int x = cx - R; x <= cx + R; ++x) {
        if (!traversable(x, y)) continue;
        double wx, wy;
        costmap_.mapToWorld(x, y, wx, wy);
        const double d = std::hypot(wx - px, wy - py);
        if (d <= cfg_.goal_tolerance && d < best) {
          best = d;
          bx = x;
          by = y;
        }
      }
    if (bx < 0) return false;
    cx = bx;
    cy = by;
    return true;
  };
  // a start inside the inscribed band / unknown: leave it via the nearest traversable cell (the original node's
  // start snapping; NavFn would only clear the robot cell)
  const bool start_snapped = !traversable(sx, sy) || (cfg_.v2 && !safe({{start.x, start.y}}));
  if (start_snapped && !(cfg_.v2 ? accessCell({start.x, start.y}, sx, sy) : snap(start.x, start.y, sx, sy))) {
    r.reason = "start_blocked";
    return r;
  }
  double ex = gx, ey = gy;  // path end: the exact goal, or the snapped cell centre
  if (!traversable(tx, ty) || (cfg_.v2 && !safe({{gx, gy}}))) {
    if (!snap(gx, gy, tx, ty)) {
      r.reason = "goal_blocked";
      return r;
    }
    costmap_.mapToWorld(tx, ty, ex, ey);
  }
  const int w = costmap_.width(), h = costmap_.height();
  const size_t n = static_cast<size_t>(w) * h;
  std::vector<double> g(n, std::numeric_limits<double>::infinity());
  std::vector<int> from(n, -1);
  std::vector<char> closed(n, 0);
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  const int s = sy * w + sx, goal = ty * w + tx;
  auto hcost = [&](int x, int y) { return std::hypot(x - tx, y - ty) * kNeutral; };
  g[s] = 0;
  open.push({hcost(sx, sy), s});
  while (!open.empty()) {
    const int i = open.top().second;
    open.pop();
    if (closed[i]) continue;
    closed[i] = 1;
    if (i == goal) break;
    const int x = i % w, y = i / w;
    for (int dy = -1; dy <= 1; ++dy)
      for (int dx = -1; dx <= 1; ++dx) {
        if (!dx && !dy) continue;
        const int nx = x + dx, ny = y + dy;
        if (!traversable(nx, ny)) continue;
        if (dx && dy && (!traversable(x + dx, y) || !traversable(x, y + dy))) continue;  // no corner cutting
        const int j = ny * w + nx;
        if (closed[j]) continue;
        const uint8_t c = costmap_.cost(nx, ny);
        const double band = (c != kUnknown && c >= clear_cost_) ? cfg_.clearance_penalty : 0.0;
        const double step = (dx && dy ? M_SQRT2 : 1.0) * (kNeutral + kFactor * (c == kUnknown ? 0 : c) + band +
                                                          (extra_.empty() ? 0 : extra_[j]));
        if (g[i] + step < g[j]) {
          g[j] = g[i] + step;
          from[j] = i;
          open.push({g[j] + hcost(nx, ny), j});
        }
      }
  }
  if (!closed[goal]) {
    r.reason = "no_path";
    return r;
  }
  std::vector<int> cells;
  for (int i = goal; i != -1; i = from[i]) cells.push_back(i);
  std::reverse(cells.begin(), cells.end());
  if (cfg_.v2) {
    // Preserve the access anchor even when the next grid step is collinear.
    Point first{start.x, start.y}, last{ex, ey};
    Point anchor = first;
    if (start_snapped) costmap_.mapToWorld(sx, sy, anchor[0], anchor[1]);
    std::vector<Point> raw{first};
    auto append = [&](Point p) {
      if (raw.back() != p) raw.push_back(p);
    };
    append(anchor);
    bool start_stub = false, end_stub = false;
    if (s != goal)
      for (int i : cells) {
        Point p;
        costmap_.mapToWorld(i % w, i / w, p[0], p[1]);
        if (i == s) start_stub = !start_snapped && p != first;
        if (i == goal) end_stub = p != last;
        append(p);
      }
    append(last);
    // A cell centre just beyond the requested endpoint can produce a
    // >90-degree turn even on a straight route. Clip only these end stubs,
    // while the constraint layer is available to check the new segment.
    if (cfg_.smoothing && s != goal) {
      auto clip = [&](size_t i) {
        const auto a = raw[i-1], b = raw[i], c = raw[i+1];
        const double dot = (b[0]-a[0])*(c[0]-b[0]) + (b[1]-a[1])*(c[1]-b[1]);
        if (dot < 0 && safe({a,c})) raw.erase(raw.begin() + i);
      };
      if (start_stub && raw.size() > 2) clip(1);
      if (end_stub && raw.size() > (start_snapped ? 3u : 2u)) clip(raw.size()-2);
    }
    auto corners =
        start_snapped ? dropCollinear(std::vector<Point>(raw.begin() + 1, raw.end())) : dropCollinear(raw);
    if (start_snapped) corners.insert(corners.begin(), first);

    enum class EmitResult { success, oversize, unsafe };
    constexpr size_t max_points = 100000;
    auto emit = [&](const std::vector<Point>& vertices, bool resampling) {
      r.poses = {first};
      r.keys = {0};
      r.access = 0;
      size_t key = 1;
      for (size_t i = 1; i < vertices.size(); i++) {
        const auto& a = vertices[i - 1];
        const auto& b = vertices[i];
        const double dx = b[0] - a[0], dy = b[1] - a[1];
        const double count = resampling ? std::ceil(std::hypot(dx, dy) / cfg_.resample_m) : 1;
        if (!(count >= 1 && count <= max_points - r.poses.size())) return EmitResult::oversize;
        const auto steps = static_cast<size_t>(count);
        for (size_t n = 1; n < steps; n++) {
          const double fraction = static_cast<double>(n) / count;
          r.poses.push_back({a[0] + dx * fraction, a[1] + dy * fraction});
        }
        r.poses.push_back(b);
        if (start_snapped && i == 1) r.access = r.poses.size() - 1;
        if (key < corners.size() && b == corners[key]) {
          r.keys.push_back(r.poses.size() - 1);
          key++;
        }
      }
      return safe(r.poses, r.access) ? EmitResult::success : EmitResult::unsafe;
    };
    auto emitted = emit(cfg_.smoothing ? corners : raw, cfg_.smoothing);
    if (cfg_.smoothing && emitted == EmitResult::unsafe) emitted = emit(raw, true);
    if (emitted != EmitResult::success) {
      r.poses.clear();
      r.keys.clear();
      r.access = 0;
      r.reason = "unsafe_or_oversize_path";
      return r;
    }
    r.cost = g[goal];
    r.ok = true;
    return r;
  }
  std::vector<std::array<double, 2>> poly{{start.x, start.y}};
  for (size_t k = start_snapped ? 0 : 1; k + 1 < cells.size(); ++k) {  // a snapped start cell is a waypoint
    double wx, wy;
    costmap_.mapToWorld(cells[k] % w, cells[k] / w, wx, wy);
    poly.push_back({wx, wy});
  }
  poly.push_back({ex, ey});
  r.poses = resample(dropCollinear(poly), cfg_.resample_m);
  r.ok = true;
  return r;
}

}  // namespace astar_planner
