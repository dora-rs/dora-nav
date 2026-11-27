#include "hybrid_planner.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "a_star.hpp"
#include "collision_checker.hpp"
#include "footprint.h"
#include "grid_costmap.h"
#include "reeds_shepp.h"

namespace hybrid_astar {

namespace {
using Clock = std::chrono::steady_clock;
struct FootprintPoint { double x, y; };
using Checker = GridCollisionChecker<GridCostmap, FootprintPoint>;
using Search = AStarAlgorithm<GridCostmap, Checker>;

constexpr double kTwoPi = 2 * M_PI;

double wrapPi(double a) { return std::remainder(a, kTwoPi); }
double wrap2Pi(double a) {
  a = std::fmod(a, kTwoPi);
  return a < 0 ? a + kTwoPi : a;
}
double dist(const SE2& a, const SE2& b) { return std::hypot(b.x - a.x, b.y - a.y); }

nav_costmap::InflationParams inflation(const HybridConfig& c) {
  nav_costmap::InflationParams p;
  p.inflation_radius = c.inflation_radius;
  p.cost_scaling = c.cost_scaling;
  p.inscribed_radius = c.footprint.size() >= 3 ? nav_costmap::Footprint(c.footprint).inscribedRadius() : 0.0;
  return p;
}

// Poses along the Reeds-Shepp curve a -> b, at most `step` apart, both ends included.
std::vector<SE2> sampleCurve(const ReedsShepp& rs, const SE2& a, const SE2& b, double step) {
  const int n = std::max(1, static_cast<int>(std::ceil(rs.distance(a, b) / step)));
  std::vector<SE2> out;
  for (int k = 0; k < n; ++k) out.push_back(rs.interpolate(a, b, static_cast<double>(k) / n));
  out.push_back(b);
  return out;
}

// The core's analytic expansion samples its Reeds-Shepp curve at even steps and skips samples on nodes the search had
// visited, so a cusp of that curve usually lies between two poses (and a gap can hold two). The Reeds-Shepp curve
// between two consecutive poses is that piece of the expansion (a piece of a shortest path is the shortest path
// between its ends); where its direction changes, the cusp becomes a pose of its own. A step whose Reeds-Shepp length
// exceeds its chord by more than kScanExcess (or 0.2 % of the length, if more: an arc of up to 0.22 rad is not
// scanned) is scanned for direction changes every kScanStep, each refined by bisection to 1e-9 m; a cusp closer than
// half of that excess to a pose is left out (the pose serves as the cusp). The first and last kEndSkip are not
// scanned: between the core's float-rounded poses a Reeds-Shepp word carries a segment of ~1e-5 m and either sign at
// its ends.
std::vector<SE2> insertCusps(const std::vector<SE2>& w, const ReedsShepp& rs) {
  constexpr double kScanExcess = 1e-4, kScanStep = 1e-3, kEndSkip = 1e-3;  // m
  std::vector<SE2> out{w.front()};
  for (size_t i = 1; i < w.size(); ++i) {
    const SE2& a = w[i - 1];
    const SE2& b = w[i];
    const double len = rs.distance(a, b);
    if (len - dist(a, b) > std::max(kScanExcess, 2e-3 * len) && len > 2 * kEndSkip) {
      auto dirAt = [&](double s) {
        int d = 1;
        rs.interpolate(a, b, s / len, &d);
        return d;
      };
      const int n = std::max(1, static_cast<int>(std::ceil((len - 2 * kEndSkip) / kScanStep)));
      double s_prev = kEndSkip;
      int d_prev = dirAt(s_prev);
      for (int k = 1; k <= n; ++k) {
        const double s = kEndSkip + (len - 2 * kEndSkip) * k / n;
        const int d = dirAt(s);
        if (d != d_prev) {
          double lo = s_prev, hi = s;  // direction d_prev at lo, d at hi
          while (hi - lo > 1e-9) {
            const double mid = 0.5 * (lo + hi);
            (dirAt(mid) == d_prev ? lo : hi) = mid;
          }
          const SE2 cusp = rs.interpolate(a, b, lo / len);
          if (dist(cusp, out.back()) > 1e-6 && dist(cusp, b) > 1e-6) out.push_back(cusp);
        }
        s_prev = s;
        d_prev = d;
      }
    }
    if (dist(b, out.back()) > 1e-9) out.push_back(b);
  }
  return out;
}

// dir of a pose = the direction of the step that reaches it (its projection on the heading); the first pose takes
// the second's.
std::vector<PathPose> withDirections(const std::vector<SE2>& w) {
  std::vector<PathPose> out;
  for (size_t i = 0; i < w.size(); ++i) {
    int dir = 1;
    if (i > 0) {
      const double dx = w[i].x - w[i - 1].x, dy = w[i].y - w[i - 1].y;
      dir = dx * std::cos(w[i - 1].yaw) + dy * std::sin(w[i - 1].yaw) < 0 ? -1 : 1;
    }
    out.push_back({w[i].x, w[i].y, wrapPi(w[i].yaw), dir});
  }
  if (out.size() > 1) out[0].dir = out[1].dir;
  return out;
}

// A pose every `step` along the poses (x, y and yaw interpolated on each step), restarting at every cusp; the cusps
// and the last pose are kept as they are. step <= 0: unchanged.
std::vector<PathPose> resample(const std::vector<PathPose>& p, double step) {
  if (step <= 0 || p.size() < 2) return p;
  std::vector<PathPose> out{p.front()};
  double carry = 0;  // distance travelled since the last emitted pose
  for (size_t i = 1; i < p.size(); ++i) {
    const PathPose& a = p[i - 1];
    const PathPose& b = p[i];
    const double dx = b.x - a.x, dy = b.y - a.y, len = std::hypot(dx, dy), dyaw = wrapPi(b.yaw - a.yaw);
    double s = step - carry;
    for (; s < len - 1e-6; s += step) {
      const double f = s / len;
      out.push_back({a.x + dx * f, a.y + dy * f, wrapPi(a.yaw + dyaw * f), b.dir});
    }
    carry = len - (s - step);
    if (i + 1 == p.size() || p[i + 1].dir != b.dir) {
      out.push_back(b);
      carry = 0;
    }
  }
  return out;
}

HybridResult run(const HybridConfig& cfg, const nav_costmap::Costmap2D& cm, const nav_costmap::Pose2D& start,
                 const nav_costmap::Pose2D& goal, Clock::time_point t0) {
  HybridResult r;
  auto fail = [&r](const char* reason) {
    r.ok = false;
    r.reason = reason;
    r.poses.clear();
    return r;
  };
  const double res = cm.resolution(), ox = cm.originX(), oy = cm.originY();
  const unsigned int bins = static_cast<unsigned int>(cfg.angle_bins);
  const double bin = kTwoPi / bins;
  GridCostmap grid(cm);
  Checker::Footprint footprint;
  for (const auto& v : cfg.footprint) footprint.push_back({v[0], v[1]});
  Checker checker(&grid);
  checker.setFootprint(footprint, false);
  const bool traverse_unknown = !cfg.unknown_is_lethal;
  // footprint at continuous map coordinates (cells) and a heading (rad)
  auto collides = [&](double cx, double cy, double yaw) { return checker.inCollision(cx, cy, yaw, traverse_unknown); };

  int mx, my;
  if (!cm.worldToMap(start.x, start.y, mx, my)) return fail("start_off_map");
  const double sx = (start.x - ox) / res, sy = (start.y - oy) / res;
  if (collides(sx, sy, start.yaw)) return fail("start_in_lethal");
  if (!cm.worldToMap(goal.x, goal.y, mx, my)) return fail("goal_off_map");
  const double gcx = (goal.x - ox) / res, gcy = (goal.y - oy) / res;
  if (collides(gcx, gcy, goal.yaw)) return fail("goal_blocked");
  if (std::hypot(goal.x - start.x, goal.y - start.y) <= cfg.goal_tolerance_xy &&
      std::fabs(wrapPi(goal.yaw - start.yaw)) <= cfg.goal_tolerance_yaw) {  // already there
    r.ok = true;
    r.poses = {{goal.x, goal.y, wrapPi(goal.yaw), 1}};
    return r;
  }
  // The search ends at the goal's node: the lattice point (cell corner, heading bin) nearest the goal, clamped to the
  // map and the bin range. The end of the path is within half a cell diagonal and half a bin of the goal.
  const unsigned int gx = static_cast<unsigned int>(std::max(0, std::min(cm.width() - 1, static_cast<int>(std::lround(gcx)))));
  const unsigned int gy = static_cast<unsigned int>(std::max(0, std::min(cm.height() - 1, static_cast<int>(std::lround(gcy)))));
  const unsigned int gb = static_cast<unsigned int>(std::lround(wrap2Pi(goal.yaw) / bin)) % bins;
  if (collides(gx, gy, gb * bin)) return fail("goal_blocked");  // the pose the path ends at

  const ReedsShepp rs(effectiveTurningRadius(cfg));
  const SE2 s{start.x, start.y, start.yaw};
  const SE2 goal_node{ox + gx * res, oy + gy * res, gb * bin};
  std::vector<SE2> way;
  if (rs.distance(s, goal_node) < 2 * std::sqrt(2.0) * res) {
    // Within one lattice step the core finds the goal node but reports "not found" (its backtrace needs two poses),
    // and would check no pose in between. The Reeds-Shepp curve to the goal node (not to the goal: that can be a much
    // longer manoeuvre), every cell of it checked; a collision is no_path (the core cannot plan this goal either).
    way = sampleCurve(rs, s, goal_node, res);
    for (const SE2& q : way)
      if (collides((q.x - ox) / res, (q.y - oy) / res, q.yaw)) return fail("no_path");
  } else {
    SearchInfo info;
    info.minimum_turning_radius = static_cast<float>(effectiveTurningRadius(cfg) / res);  // in cells
    info.non_straight_penalty = static_cast<float>(cfg.non_straight_penalty);
    info.change_penalty = static_cast<float>(cfg.change_penalty);
    info.reverse_penalty = static_cast<float>(cfg.reverse_penalty);
    info.cost_penalty = static_cast<float>(cfg.cost_penalty);
    info.analytic_expansion_ratio = static_cast<float>(cfg.analytic_expansion_ratio);
    // a fresh search each time: createGraph sets up the (static) motion table only for a new instance
    Search a_star(MotionModel::REEDS_SHEPP, info);
    int max_iterations = cfg.max_iterations;
    a_star.initialize(traverse_unknown, max_iterations, cfg.max_on_approach_iterations, cfg.max_planning_time_s);
    a_star.setFootprint(footprint, false);
    GridCostmap* grid_ptr = &grid;
    a_star.createGraph(grid.getSizeInCellsX(), grid.getSizeInCellsY(), bins, grid_ptr);
    double st = wrap2Pi(start.yaw) / bin;
    if (st >= bins) st -= bins;
    a_star.setStart(static_cast<unsigned int>(sx), static_cast<unsigned int>(sy), static_cast<unsigned int>(st));
    a_star.getStart()->setPose(NodeSE2::Coordinates(sx, sy, st));  // the exact start, not its cell
    a_star.setGoal(gx, gy, gb);
    NodeSE2::CoordinateVector path;  // goal first, without the start
    int iterations = 0;
    const bool found = a_star.createPath(path, iterations, 0.0f);
    r.iterations = iterations;
    if (!found) {
      const bool limit = iterations >= max_iterations ||
                         std::chrono::duration<double>(Clock::now() - t0).count() >= cfg.max_planning_time_s;
      return fail(limit ? "search_limit" : "no_path");
    }
    way.push_back(s);
    for (auto c = path.rbegin(); c != path.rend(); ++c) way.push_back({ox + c->x * res, oy + c->y * res, c->theta * bin});
  }
  std::vector<PathPose> poses = withDirections(insertCusps(way, rs));
  if (!cfg.allow_reverse && std::any_of(poses.begin(), poses.end(), [](const PathPose& q) { return q.dir < 0; }))
    return fail("no_path");
  r.poses = resample(poses, cfg.resample_m);
  r.ok = true;
  return r;
}
}  // namespace

HybridPlanner::HybridPlanner(HybridConfig cfg, const nav_costmap::OccupancyGrid& map)
    : cfg_(std::move(cfg)), costmap_(map, inflation(cfg_)) {}

void HybridPlanner::onScan(const nav_costmap::Pose2D& robot, const nav_costmap::LaserScan& scan) {
  costmap_.updateObstacles(robot, scan, cfg_.obstacle);
}

void HybridPlanner::clearObstacles() { costmap_.clearObstacles(); }

HybridResult HybridPlanner::plan(const nav_costmap::Pose2D& start, const nav_costmap::Pose2D& goal) const {
  const auto t0 = Clock::now();
  HybridResult r;
  try {
    r = run(cfg_, costmap_, start, goal, t0);
  } catch (...) {  // the core throws on inputs it cannot plan with; plan() never throws
    r = HybridResult();
    r.reason = "no_path";
  }
  r.time_s = std::chrono::duration<double>(Clock::now() - t0).count();
  return r;
}

}  // namespace hybrid_astar
