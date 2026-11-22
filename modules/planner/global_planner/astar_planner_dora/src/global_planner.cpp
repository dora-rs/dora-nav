#include "global_planner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace astar_planner {

using nav_costmap::kInscribed;
using nav_costmap::kLethal;
using nav_costmap::kUnknown;

namespace {
nav_costmap::InflationParams inflation(const PlannerConfig& c) {
  nav_costmap::InflationParams p;
  p.inflation_radius = c.inflation_radius; p.cost_scaling = c.cost_scaling; p.inscribed_radius = c.inscribedRadius();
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
    while (s < len - 1e-9) { out.push_back({p[i - 1][0] + dx * s / len, p[i - 1][1] + dy * s / len}); s += step; }
    carry = len - (s - step);
  }
  const auto& last = p.back();
  if (std::hypot(out.back()[0] - last[0], out.back()[1] - last[1]) > 1e-9) out.push_back(last);
  return out;
}
}  // namespace

GlobalPlanner::GlobalPlanner(PlannerConfig cfg, const nav_costmap::OccupancyGrid& map)
    : cfg_(std::move(cfg)), costmap_(map, inflation(cfg_)) {
  const double r_in = cfg_.inscribedRadius();
  if (cfg_.clearance_radius > 0 && cfg_.clearance_penalty > 0) {
    clear_cost_ = cfg_.clearance_radius <= r_in
                      ? kInscribed
                      : cfg_.clearance_radius <= cfg_.inflation_radius
                            ? static_cast<int>((kInscribed - 1) * std::exp(-cfg_.cost_scaling * (cfg_.clearance_radius - r_in)))
                            : 1;  // beyond the inflation radius: any inflated cell is in the band
  }
}

void GlobalPlanner::onScan(const nav_costmap::Pose2D& robot, const nav_costmap::LaserScan& scan) {
  costmap_.updateObstacles(robot, scan, cfg_.obstacle);
}

void GlobalPlanner::clearObstacles() { costmap_.clearObstacles(); }

bool GlobalPlanner::traversable(int mx, int my) const {
  if (mx < 0 || my < 0 || mx >= costmap_.width() || my >= costmap_.height()) return false;
  const uint8_t c = costmap_.cost(mx, my);
  if (c == kUnknown) return !cfg_.unknown_is_lethal;
  return c < kInscribed;
}

PlanResult GlobalPlanner::plan(const nav_costmap::Pose2D& start, double gx, double gy) const {
  PlanResult r;
  int sx, sy, tx, ty;
  if (!costmap_.worldToMap(start.x, start.y, sx, sy)) { r.reason = "start_off_map"; return r; }
  if (costmap_.cost(sx, sy) == kLethal) { r.reason = "start_in_lethal"; return r; }
  if (!costmap_.worldToMap(gx, gy, tx, ty)) { r.reason = "goal_off_map"; return r; }
  // nearest traversable cell within goal_tolerance of (px, py) (cell cx, cy), or false
  auto snap = [&](double px, double py, int& cx, int& cy) {
    const int R = static_cast<int>(std::ceil(cfg_.goal_tolerance / costmap_.resolution()));
    double best = std::numeric_limits<double>::infinity();
    int bx = -1, by = -1;
    for (int y = cy - R; y <= cy + R; ++y)
      for (int x = cx - R; x <= cx + R; ++x) {
        if (!traversable(x, y)) continue;
        double wx, wy; costmap_.mapToWorld(x, y, wx, wy);
        const double d = std::hypot(wx - px, wy - py);
        if (d <= cfg_.goal_tolerance && d < best) { best = d; bx = x; by = y; }
      }
    if (bx < 0) return false;
    cx = bx; cy = by;
    return true;
  };
  // a start inside the inscribed band / unknown: leave it via the nearest traversable cell (the original node's start
  // snapping; NavFn would only clear the robot cell)
  const bool start_snapped = !traversable(sx, sy);
  if (start_snapped && !snap(start.x, start.y, sx, sy)) { r.reason = "start_blocked"; return r; }
  double ex = gx, ey = gy;  // path end: the exact goal, or the snapped cell centre
  if (!traversable(tx, ty)) {
    if (!snap(gx, gy, tx, ty)) { r.reason = "goal_blocked"; return r; }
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
  g[s] = 0; open.push({hcost(sx, sy), s});
  while (!open.empty()) {
    const int i = open.top().second; open.pop();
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
        const double step = (dx && dy ? M_SQRT2 : 1.0) * (kNeutral + kFactor * (c == kUnknown ? 0 : c) + band);
        if (g[i] + step < g[j]) { g[j] = g[i] + step; from[j] = i; open.push({g[j] + hcost(nx, ny), j}); }
      }
  }
  if (!closed[goal]) { r.reason = "no_path"; return r; }
  std::vector<int> cells;
  for (int i = goal; i != -1; i = from[i]) cells.push_back(i);
  std::reverse(cells.begin(), cells.end());
  std::vector<std::array<double, 2>> poly{{start.x, start.y}};
  for (size_t k = start_snapped ? 0 : 1; k + 1 < cells.size(); ++k) {  // a snapped start cell is a waypoint
    double wx, wy; costmap_.mapToWorld(cells[k] % w, cells[k] / w, wx, wy);
    poly.push_back({wx, wy});
  }
  poly.push_back({ex, ey});
  r.poses = resample(dropCollinear(poly), cfg_.resample_m);
  r.ok = true;
  return r;
}

}  // namespace astar_planner
