// HybridPlanner -- Hybrid-A* (core/: bmegli's search from Nav2 Smac, Reeds-Shepp primitives and analytic expansion,
// polygon footprint check) on a nav_costmap::Costmap2D (static map + scan obstacle layer + inflation, as the astar
// planner's). A footprint pose collides when a cell under it is lethal, or unknown with unknown_is_lethal: a cell of
// its outline or a cell whose centre lies inside the polygon (core/collision_checker.hpp). Each plan() builds a fresh
// search (the core's motion table is static, shared by every planner in the process).
//   plan: start_off_map / start_in_lethal (footprint at the start collides) / goal_off_map / goal_blocked (footprint
//   at the goal collides); a start within goal_tolerance_xy / _yaw of the goal is a one-pose path (the goal);
//   goal_blocked (footprint at the goal's node collides). The path ends at the goal's node: its cell and heading bin
//   (within one cell and one bin of the goal). A node within one lattice step (Reeds-Shepp length < 2 sqrt(2) cells,
//   which the core reports as not found) is reached on the Reeds-Shepp curve, each cell of it collision-checked (a
//   collision is no_path); otherwise by the search, from the exact start. A failed search is search_limit when it
//   used max_iterations or max_planning_time_s, else no_path; an exception from the core is no_path.
//   allow_reverse false: a path that reverses is no_path (the core always searches forward and reverse).
//   start escape (start_escape_footprint non-empty and start_escape_m > 0; tools/profile renders the body grown by the
//   stop zone only, the footprint being grown by the stop zone + plan_clearance): a start whose footprint collides but
//   whose escape footprint does not is planned from (else start_in_lethal). Within start_escape_m of the start (the
//   rear axle's straight-line distance) a pose whose footprint collides is valid when its escape footprint is clear and
//   no more collision cells lie under its footprint than at the start (never deeper into the margin); beyond, the
//   footprint as always. The goal's checks are never relaxed. HybridResult::start_escape tells it was used. A start
//   clear of the margin plans exactly as without it.
//   final approach (final_approach_m > 0; tools/profile renders 0.8 m for an Ackermann robot): from a start within
//   final_approach_m of the goal (rear axle, straight line; farther, a manoeuvre's middle, is planned as found), a path whose last
//   direction segment is shorter than final_approach_m / 2 (near the goal Hybrid-A* plans a string of 0.1-0.5 m
//   segments, each of which the car turns only part of the planned heading on, under a few cm of localisation noise)
//   is replaced by a path to a staging pose final_approach_m before the goal along its heading (behind it: a forward
//   approach; ahead of it: a reverse one) and the straight line from that path's end to the goal, both tried, the
//   cheaper (length + 0.3 m per cusp) of those whose line (footprint every half cell at the goal's heading) and leg are
//   clear. Neither possible: the path as found. HybridResult::final_approach tells it was used. The hysteresis (a
//   staging pose final_approach_m away, a direct path kept from final_approach_m / 2 on) keeps the replan at the
//   staging cusp on the straight line.
//   path: from the exact start; a Reeds-Shepp cusp between two of the search's poses becomes a pose; dir of a pose is
//   the direction the car moves to reach it (+1 forward, -1 reverse: the step's projection on the heading; the first
//   pose takes the second's), so a cusp is the last pose of its run; resampled every resample_m, restarting at each
//   cusp, keeping every cusp and the last pose; yaw in [-pi, pi].
#pragma once

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include "costmap2d.h"
#include "hybrid_config.h"
#include "occupancy_grid.h"
#include "pose2d.h"

namespace hybrid_astar {

struct PathPose { double x, y, yaw; int dir; };

struct HybridResult {
  bool ok = false;
  std::string reason;
  std::vector<PathPose> poses;
  int iterations = 0;  // the search's expansions (0 when it did not run)
  double time_s = 0;   // time in plan()
  bool start_escape = false;  // planned out of a start in the planning margin (start escape)
  bool final_approach = false;  // the path ends with the final approach (staging pose + straight line)
};

class HybridPlanner {
 public:
  HybridPlanner(HybridConfig cfg, const nav_costmap::OccupancyGrid& map);
  void onScan(const nav_costmap::Pose2D& robot, const nav_costmap::LaserScan& scan);
  void clearObstacles();
  HybridResult plan(const nav_costmap::Pose2D& start, const nav_costmap::Pose2D& goal) const;
  // Whether a footprint (base frame, >= 3 vertices) at a pose collides on the current costmap, by the planner's rule.
  bool collides(const std::vector<std::array<double, 2>>& footprint, const nav_costmap::Pose2D& pose) const;
  const nav_costmap::Costmap2D& costmap() const { return costmap_; }
  const HybridConfig& config() const { return cfg_; }

 private:
  using Clock = std::chrono::steady_clock;
  void finalApproach(const nav_costmap::Pose2D& start, const nav_costmap::Pose2D& goal, Clock::time_point t0,
                     HybridResult& r) const;
  HybridConfig cfg_;
  nav_costmap::Costmap2D costmap_;
};

}  // namespace hybrid_astar
