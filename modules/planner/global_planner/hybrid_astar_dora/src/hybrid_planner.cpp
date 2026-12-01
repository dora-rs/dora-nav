#include "hybrid_planner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>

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

// The start escape (start_escape_footprint, start_escape_m; see hybrid_planner.h): a pose whose footprint collides
// is still valid when it is within `radius` (cells) of the start, its escape footprint is clear, and no more
// collision cells lie under its footprint than under the start's (max_cells).
struct Escape {
  Checker zone;
  double sx, sy, radius;
  uint32_t max_cells;
};

// The core's collision checker (the search and the adapter's checks): Checker, plus the start escape once set. Without
// one it is Checker (same results: the core's paths are unchanged).
class EscapeChecker : public Checker {
 public:
  explicit EscapeChecker(GridCostmap* costmap) : Checker(costmap) {}
  void setEscape(std::shared_ptr<Escape> e) { escape_ = std::move(e); }

  bool inCollision(const float& x, const float& y, const float& theta, const bool& traverse_unknown) {
    if (!Checker::inCollision(x, y, theta, traverse_unknown)) return false;  // getCost(): the footprint's outline
    if (!escape_ || std::hypot(x - escape_->sx, y - escape_->sy) > escape_->radius) return true;
    if (escape_->zone.inCollision(x, y, theta, traverse_unknown)) return true;
    return collisionCells(x, y, theta, traverse_unknown) > escape_->max_cells;
  }

  // Collision cells under the footprint at (x, y, theta) (continuous map cells): those its outline passes plus those
  // whose centre lies inside it (a cell can count twice); off the map: UINT32_MAX.
  uint32_t collisionCells(double x, double y, double theta, bool traverse_unknown) {
    double wx, wy;
    this->costmap_->mapToWorld(x, y, wx, wy);
    const Footprint& o = this->orient(wx, wy, theta);
    uint64_t n = 0;
    for (size_t a = 0, b = o.size() - 1; a < o.size(); b = a++) {
      unsigned int x0, y0, x1, y1;
      if (!this->worldToMap(o[b].x, o[b].y, x0, y0) || !this->worldToMap(o[a].x, o[a].y, x1, y1)) return UINT32_MAX;
      for (LineIterator line(x0, y0, x1, y1); line.isValid(); line.advance()) {
        const double c = this->pointCost(line.getX(), line.getY());
        n += c == GridCostmap::OCCUPIED || (!traverse_unknown && c == GridCostmap::UNKNOWN);
      }
    }
    const std::vector<uint32_t>& s = this->collisionTable(traverse_unknown);
    const InteriorCells& c = *this->cells_;
    const size_t k = o.size();
    std::vector<double> u(k), v(k), cross;
    double vmin = 1e300, vmax = -1e300;
    for (size_t i = 0; i < k; ++i) {
      u[i] = (o[i].x - c.u0) / c.du;
      v[i] = (o[i].y - c.v0) / c.dv;
      vmin = std::min(vmin, v[i]);
      vmax = std::max(vmax, v[i]);
    }
    const int j0 = std::max(0, static_cast<int>(std::ceil(vmin)));
    const int j1 = std::min(static_cast<int>(c.h) - 1, static_cast<int>(std::floor(vmax)));
    for (int j = j0; j <= j1; ++j) {  // each row's spans inside the polygon (even-odd), as interiorCollides
      cross.clear();
      for (size_t a = 0, b = k - 1; a < k; b = a++)
        if ((v[a] <= j) != (v[b] <= j)) cross.push_back(u[b] + (j - v[b]) * (u[a] - u[b]) / (v[a] - v[b]));
      std::sort(cross.begin(), cross.end());
      for (size_t i = 0; i + 1 < cross.size(); i += 2) {
        const int a = std::max(0, static_cast<int>(std::ceil(cross[i])));
        const int b = std::min(static_cast<int>(c.w) - 1, static_cast<int>(std::floor(cross[i + 1])));
        if (a <= b) n += this->count(s, a, b, j, j);
      }
    }
    return static_cast<uint32_t>(std::min<uint64_t>(n, UINT32_MAX));
  }

 private:
  std::shared_ptr<Escape> escape_;
};

using Search = AStarAlgorithm<GridCostmap, EscapeChecker>;

// The search, with the start escape handed to its checker (after createGraph, which makes the checker).
class EscapeSearch : public Search {
 public:
  using Search::Search;
  void setEscape(std::shared_ptr<Escape> e) { _collision_checker.setEscape(std::move(e)); }
};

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
    r.start_escape = false;
    return r;
  };
  const double res = cm.resolution(), ox = cm.originX(), oy = cm.originY();
  const unsigned int bins = static_cast<unsigned int>(cfg.angle_bins);
  const double bin = kTwoPi / bins;
  GridCostmap grid(cm);
  Checker::Footprint footprint;
  for (const auto& v : cfg.footprint) footprint.push_back({v[0], v[1]});
  EscapeChecker checker(&grid);
  checker.setFootprint(footprint, false);
  const bool traverse_unknown = !cfg.unknown_is_lethal;
  // footprint at continuous map coordinates (cells) and a heading (rad); the start escape, once set, applies
  auto collides = [&](double cx, double cy, double yaw) { return checker.inCollision(cx, cy, yaw, traverse_unknown); };
  // the footprint alone (the goal's checks: the escape is for leaving the start)
  auto collidesFull = [&](double cx, double cy, double yaw) {
    return checker.Checker::inCollision(cx, cy, yaw, traverse_unknown);
  };

  int mx, my;
  if (!cm.worldToMap(start.x, start.y, mx, my)) return fail("start_off_map");
  const double sx = (start.x - ox) / res, sy = (start.y - oy) / res;
  std::shared_ptr<Escape> escape;
  if (collidesFull(sx, sy, start.yaw)) {
    // start escape: only when the footprint grown by less (the stop zone) is clear here
    if (cfg.start_escape_footprint.size() < 3 || !(cfg.start_escape_m > 0)) return fail("start_in_lethal");
    Checker::Footprint zone_fp;
    for (const auto& v : cfg.start_escape_footprint) zone_fp.push_back({v[0], v[1]});
    Checker zone(&grid);
    zone.setFootprint(zone_fp, false);
    if (zone.inCollision(sx, sy, start.yaw, traverse_unknown)) return fail("start_in_lethal");
    escape = std::make_shared<Escape>(Escape{zone, sx, sy, cfg.start_escape_m / res,
                                             checker.collisionCells(sx, sy, start.yaw, traverse_unknown)});
    checker.setEscape(escape);
    r.start_escape = true;
  }
  if (!cm.worldToMap(goal.x, goal.y, mx, my)) return fail("goal_off_map");
  const double gcx = (goal.x - ox) / res, gcy = (goal.y - oy) / res;
  if (collidesFull(gcx, gcy, goal.yaw)) return fail("goal_blocked");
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
  if (collidesFull(gx, gy, gb * bin)) return fail("goal_blocked");  // the pose the path ends at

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
    EscapeSearch a_star(MotionModel::REEDS_SHEPP, info);
    int max_iterations = cfg.max_iterations;
    a_star.initialize(traverse_unknown, max_iterations, cfg.max_on_approach_iterations, cfg.max_planning_time_s);
    a_star.setFootprint(footprint, false);
    GridCostmap* grid_ptr = &grid;
    a_star.createGraph(grid.getSizeInCellsX(), grid.getSizeInCellsY(), bins, grid_ptr);
    if (escape) a_star.setEscape(escape);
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
// Length of the path's last direction segment (the poses reached in the last pose's direction) and the number of cusps.
double lastSegmentLength(const std::vector<PathPose>& p) {
  double len = 0;
  for (size_t i = p.size(); i-- > 1 && p[i].dir == p.back().dir;) len += std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
  return len;
}
int cuspCount(const std::vector<PathPose>& p) {
  int n = 0;
  for (size_t i = 2; i < p.size(); ++i) n += p[i].dir != p[i - 1].dir;
  return n;
}
double pathLength(const std::vector<PathPose>& p) {
  double len = 0;
  for (size_t i = 1; i < p.size(); ++i) len += std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
  return len;
}
}  // namespace

HybridPlanner::HybridPlanner(HybridConfig cfg, const nav_costmap::OccupancyGrid& map)
    : cfg_(std::move(cfg)), costmap_(map, inflation(cfg_)) {}

void HybridPlanner::onScan(const nav_costmap::Pose2D& robot, const nav_costmap::LaserScan& scan) {
  costmap_.updateObstacles(robot, scan, cfg_.obstacle);
}

void HybridPlanner::clearObstacles() { costmap_.clearObstacles(); }

bool HybridPlanner::collides(const std::vector<std::array<double, 2>>& footprint, const nav_costmap::Pose2D& q) const {
  GridCostmap grid(costmap_);
  Checker checker(&grid);
  Checker::Footprint fp;
  for (const auto& v : footprint) fp.push_back({v[0], v[1]});
  checker.setFootprint(fp, false);
  int mx, my;
  if (!costmap_.worldToMap(q.x, q.y, mx, my)) return true;
  return checker.inCollision((q.x - costmap_.originX()) / costmap_.resolution(),
                             (q.y - costmap_.originY()) / costmap_.resolution(), q.yaw, !cfg_.unknown_is_lethal);
}

HybridResult HybridPlanner::plan(const nav_costmap::Pose2D& start, const nav_costmap::Pose2D& goal) const {
  const auto t0 = Clock::now();
  HybridResult r;
  try {
    r = run(cfg_, costmap_, start, goal, t0);
    if (r.ok) finalApproach(start, goal, t0, r);
  } catch (...) {  // the core throws on inputs it cannot plan with; plan() never throws
    r = HybridResult();
    r.reason = "no_path";
  }
  r.time_s = std::chrono::duration<double>(Clock::now() - t0).count();
  return r;
}

// The final approach (hybrid_planner.h): from a start within final_approach_m of the goal, a path whose last
// direction segment is shorter than half of final_approach_m is replaced, when possible, by a path to a staging pose final_approach_m before the goal along the
// goal's heading (behind it for a forward approach, ahead of it for a reverse one) and the straight line from there to
// the goal. Both approaches are tried; the shorter (length + kCuspCost per cusp) whose line and leg are clear wins.
void HybridPlanner::finalApproach(const nav_costmap::Pose2D& start, const nav_costmap::Pose2D& goal,
                                  Clock::time_point t0, HybridResult& r) const {
  constexpr double kCuspCost = 0.3;  // m per cusp: a stop, the dwell and a replan
  const double d = cfg_.final_approach_m;
  if (!(d > 0) || r.poses.size() < 2 || lastSegmentLength(r.poses) >= 0.5 * d) return;
  if (std::hypot(goal.x - start.x, goal.y - start.y) > d) return;  // near the goal only: not in a manoeuvre's middle
  const double c = std::cos(goal.yaw), s = std::sin(goal.yaw);
  std::vector<PathPose> best;
  double best_cost = 1e18;
  int iterations = r.iterations;
  for (const int dir : {1, -1}) {
    const nav_costmap::Pose2D stage{goal.x - dir * d * c, goal.y - dir * d * s, goal.yaw};
    bool clear = true;  // the line stage -> goal at the goal's heading, every half cell
    const int n = std::max(1, static_cast<int>(std::ceil(d / (0.5 * costmap_.resolution()))));
    for (int k = 0; k <= n && clear; ++k)
      clear = !collides(cfg_.footprint, {stage.x + (goal.x - stage.x) * k / n, stage.y + (goal.y - stage.y) * k / n, goal.yaw});
    if (!clear) continue;
    HybridResult leg = run(cfg_, costmap_, start, stage, t0);
    iterations += leg.iterations;
    if (!leg.ok || leg.poses.empty()) continue;
    std::vector<PathPose> p = leg.poses;
    const PathPose a = p.back();
    const double len = std::hypot(goal.x - a.x, goal.y - a.y);
    const int m = std::max(1, static_cast<int>(std::ceil(len / (cfg_.resample_m > 0 ? cfg_.resample_m : 0.1) - 1e-9)));
    for (int k = 1; k <= m; ++k)
      p.push_back({a.x + (goal.x - a.x) * k / m, a.y + (goal.y - a.y) * k / m, wrapPi(goal.yaw), dir});
    if (p.size() > 1 && leg.poses.size() == 1) p[0].dir = dir;
    const double cost = pathLength(p) + kCuspCost * cuspCount(p);
    if (cost < best_cost) { best_cost = cost; best = std::move(p); r.start_escape = leg.start_escape; }
  }
  r.iterations = iterations;
  if (best.empty()) return;
  r.poses = std::move(best);
  r.final_approach = true;
}

}  // namespace hybrid_astar
