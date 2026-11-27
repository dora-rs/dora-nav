# Vendored code in this module

## reeds_shepp.h / reeds_shepp.cpp

- Upstream: https://github.com/ompl/ompl, tag 1.7.0
  - `src/ompl/base/spaces/src/ReedsSheppStateSpace.cpp`
  - `src/ompl/base/spaces/ReedsSheppStateSpace.h`
- License: BSD-3-Clause (Copyright (c) 2010, Rice University). The license header is kept verbatim at the top of both files.
- Reference copy (outside the repo): `~/nvme/dora-lab/hunter/vendor/ompl_rs/`
- Modifications:
  - Plain `SE2 {x, y, yaw}` instead of `ompl::base::State` / `SE2StateSpace`; no `StateSpace` base class, no `MotionValidator`, no `ReedsSheppMotionValidator`, no boost, no OMPL headers.
  - Class `ReedsShepp` with `distance(a, b)` and `interpolate(a, b, t, int* dir)`; `dir` is the new output (+1 forward, -1 reverse at that point of the path, from the sign of the current segment length).
  - Path-word math (the 48 path words, `reedsShepp(x, y, phi)`) is unchanged, except `std::` qualifiers and `pi` as a literal; the path type table and path struct moved into an anonymous namespace.
  - `interpolate` yaw wrap uses `mod2pi` (same result as OMPL's `SO2::enforceBounds`).

## Hybrid-A* core: a_star.hpp, a_star.tpp, node_se2.hpp, node_se2.cpp, node_basic.hpp, collision_checker.hpp, constants.hpp, types.hpp, options.hpp

- Upstream: https://github.com/bmegli/hybrid-a-star, commit `5e3a10e499fa8b223a0e43fe9d43a9ef755570ec` (2022-07-09), files
  at the repository root. bmegli's code is a ROS-free rewrite of navigation2's `nav2_smac_planner` (2020).
- License: Apache-2.0 (Copyright (c) 2020 Samsung Research America; a_star.* and node_se2.cpp also (c) 2020 Applied
  Electric Vehicles Pty Ltd; modifications (c) 2021 Bartosz Meglicki). The license headers are kept verbatim; each file
  has a "Modified for DORA_NAV hybrid_astar_dora (2026)" notice under them (Apache-2.0 section 4(b)). The license
  text is `LICENSE-Apache-2.0` in this directory.
- Reference copy (outside the repo): `~/nvme/dora-lab/hunter/vendor/hybrid-a-star/`
- Not vendored: `smoother.hpp`, `smoother_cost_function.hpp` (Ceres, Eigen), `examples/` (OpenCV), `maps/`,
  `CMakeLists.txt`. Nothing here needs OMPL, Ceres, OpenCV or Eigen.
- In every file: namespace `nav2_smac_planner` -> `hybrid_astar` (doc comments too); include guards
  `NAV2_SMAC_PLANNER__*` -> `HYBRID_ASTAR__*`. Everything else is copied as is, except:
  - `a_star.hpp`: `#include <Eigen/Core>` and `squaredDistance(Eigen::Vector2d, Eigen::Vector2d)` removed (the
    function has no caller here; it was the only use of Eigen). Planning deadline (Task 3), as navigation2 Humble
    (`nav2_smac_planner` 1.1.20, `include/nav2_smac_planner/a_star.hpp` lines 89-96, 235, 241): `initialize` takes a
    fourth parameter `max_planning_time` (s), stored in `_max_planning_time`; `_timing_interval = 5000`.
  - `a_star.tpp`:
    - the OMPL includes (upstream lines 18-20) are replaced by `<algorithm>`, `<cmath>`, `<limits>`;
    - `getAnalyticPath` (upstream lines 276-304) builds `SE2` poses and calls `ReedsShepp::distance` /
      `ReedsShepp::interpolate` instead of `ompl::base::ScopedState` and the OMPL state space (same poses: yaw =
      theta bin x bin size; interpolate returns yaw in [-pi, pi], wrapped into [0, bins) as before);
    - `tryAnalyticExpansion` checks only `MotionModel::REEDS_SHEPP` (Dubins removed);
    - bug fix: `possible_nodes.reserve(num_intervals)` instead of `reserve(num_intervals - 1)`. With the goal closer
      than sqrt(2) cells (`num_intervals` 0) the unsigned subtraction wrapped to UINT_MAX and the reserve threw
      `std::bad_alloc` (test `HybridCore.GoalNextToStartDoesNotThrow`). Later nav2_smac_planner reserves
      `num_intervals` the same way.
    - planning deadline (Task 3), as navigation2 Humble (`nav2_smac_planner` 1.1.20, `src/a_star.cpp` lines 230 and
      268-274): `createPath` records `std::chrono::steady_clock` at its start and, every `_timing_interval`
      iterations (also before the first), returns `false` once the elapsed time reaches `_max_planning_time`;
      `initialize` stores it, the constructor sets it to 0. The adapter calls a `false` with the iterations or the
      time used up `search_limit` (tests `HybridPlanner.SearchLimitIsAnError`, `.SearchTimeLimitIsAnError`).
    - bug fix (Task 3), `getAnalyticPath`'s poses, as navigation2 Humble (`nav2_smac_planner` 1.1.20,
      `src/analytic_expansion.cpp` lines 199-203 "Reset to initial poses", 219-236 `setAnalyticPath`): each sampled
      node is stored with its pose before the expansion and its sample's pose; every sampled node gets its original
      pose back (on abort as before, and now also on success), then the nodes taken into the path get their sample's
      pose; the goal's own node is never taken in mid-curve (Humble's `getIndex() != goal_node->getIndex()`).
      Upstream left a node the search had visited at a sample's pose when the curve re-entered its cell and heading
      bin -- even the expansion's origin, which is on the returned path (in `HybridPlanner.UTurnInBox` that put a
      7 cm forward-back wiggle, two extra cusps, into the path) -- and chained the goal's node mid-curve and then
      made it the parent of a later sample, a parent cycle `backtracePath` never leaves. Tests
      `HybridCore.AnalyticExpansionKeepsVisitedPoses`, `.AnalyticExpansionThroughGoalCellEndsAtGoal`. Unlike Humble,
      the poses are restored in reverse order (so a node sampled twice ends with its original pose), and visited
      nodes are still skipped (upstream bmegli), not replaced by detached copies: the path then has a gap there,
      which the adapter follows on the Reeds-Shepp curve (src/hybrid_planner.cpp `insertCusps`).
    - analytic tail to the goal node's pose (plan 3, Task 1), as navigation2 Humble (`nav2_smac_planner` 1.1.20,
      `src/analytic_expansion.cpp` lines 130-132): `getAnalyticPath` targets `_goal->pose`, not `_goal_coordinates`.
      The path ends at the goal node's pose, which `getNeighbors` can overwrite, so the tail could aim at a point the
      path does not end at. The two have never differed in a probe (0/144), so no test fails without this change; the
      existing search tests (`HybridCore.*`, `HybridPlanner.*`) cover that it still ends at the goal.
  - `node_se2.hpp`: `#include <ompl/base/StateSpace.h>` (upstream line 25) -> `"reeds_shepp.h"`;
    `MotionTable::state_space` (upstream line 127) is `std::shared_ptr<ReedsShepp>`; `initDubin` removed.
    `computeWavefrontHeuristic`: the neighbour offsets (`neighborhood`) are a plain local, not `static const`
    (upstream line 497 of the vendored file). Upstream computes them once from the first map's width, so a later map
    of another width in the same process got a wrong wavefront heuristic; they are now rebuilt from each map's width.
    Covered by `HybridCore.WavefrontFollowsMapWidth`.
    Bug fix (final review C1), `computeWavefrontHeuristic`'s loop: `while (!q.empty())` instead of
    `while (!q.empty() || idx == start_index)` (`start_index` removed; `start_x`, `start_y` stay in the signature,
    unused). The wavefront starts at the goal's cell and expands only from cells below INSCRIBED; with the goal in
    the start's cell and that cell INSCRIBED or above (an unknown cell under the rear axle, a lethal cell within the
    inscribed radius), the extra clause kept the loop going after its only cell was popped, and `front()` / `pop()`
    ran on the empty queue (undefined behaviour: a segfault in `plan()`, which no `catch` can stop). Reached by a
    goal in the robot's own cell facing another way (a turn on the spot). Since the interior footprint check
    (collision_checker.hpp below) such a start is mostly `start_in_lethal` first, but not with `unknown_is_lethal`
    false (an unknown cell is no collision then). The clause only ever matters in that case, so every other
    wavefront is unchanged; Humble replaced the function altogether (obstacle heuristic). Tests
    `HybridCore.WavefrontGoalInNonExpandingStartCell`, `HybridPlanner.UTurnOnUnknownStartCellReturns`,
    `.UTurnNearLethalCellBehindStartReturns`, `.UTurnOnUnknownStartCellTraversingUnknownReturns`.
  - `node_se2.cpp`:
    - the OMPL includes (upstream lines 23-25) are replaced by `<limits>`, `<stdexcept>`;
    - `initDubin` removed; its comments explaining the primitive angle and deflections moved into `initReedsShepp`,
      whose comment pointed at them; `initReedsShepp` creates `std::make_shared<ReedsShepp>(minimum_turning_radius)`
      (upstream line 146);
    - `getHeuristicCost` (upstream lines 256-266) calls `ReedsShepp::distance` on `SE2` poses;
    - `initMotionModel`: no Dubins case; the `throw` for any other model is kept, its message names only Reeds-Shepp.
    - bug fix (Task 3 fix round 1), `getTraversalCost` (upstream line 244): the reverse penalty multiplies the cost
      of a step whose own motion primitive reverses (`child->getMotionPrimitiveIndex() > 2`), as navigation2 Humble
      (`nav2_smac_planner` 1.1.20, `src/node_hybrid.cpp` line 337). Upstream tested the parent's primitive, so the
      reversing step cost nothing extra and the forward step after it paid instead. Only this condition is taken
      from Humble (its other cost terms are not). Test `HybridCore.ReversePenaltyOnTheReversingStep`.
  - `constants.hpp`: `MotionModel` keeps `UNKNOWN = 0` and `REEDS_SHEPP = 4`; `VON_NEUMANN`, `MOORE`, `DUBIN` and their
    `toString` / `fromString` branches removed (only Reeds-Shepp is implemented for `NodeSE2`).
  - `collision_checker.hpp`: the base class is `FootprintCollisionChecker` from this namespace (was `fcc::`), included
    from this directory (was `footprint-collision-checker/footprint_collision_checker.hpp`).
    Behaviour change (final review I1), `GridCollisionChecker::inCollision` with a polygon footprint: a pose collides
    when any cell under the polygon is a collision cell (lethal; unknown too unless `traverse_unknown`) -- a cell of
    its outline, as upstream, or a cell whose centre lies inside the polygon (even-odd rule). Upstream tested the
    outline cells only (Nav2 Humble also rasterises only the edges, after a look at the centre cell's cost, which
    catches an obstacle within the inscribed radius but not the rest of the interior); a motion primitive is
    ~0.18 m (R 2.1 m, 0.05 m cells), so an obstacle thinner than that (a post, a chair leg, one scan point) could lie
    inside the footprint at every pose of a path (final review probe A: a 1-cell, a 0.05 x 0.30 m and a 0.10 x
    0.30 m obstacle on a straight route, each inside the robot outline at 8 or more poses; now each path goes round
    it). Near a wall a cell can have its centre inside the polygon while the rasterised edge (between the cells of
    the vertices) passes the next cell: such a pose is now a collision too (an 8 m route on a 20 x 12 m map round an
    8 m wall met one, at the wall's end, in 169k expansions: 169,401 instead of 169,312). This one function serves
    every pose check: search primitives, analytic expansion samples, and the adapter's start, goal and one-step
    checks. Also with `traverse_unknown` an unknown outline cell no longer hides a lethal one (upstream returned
    "free" whenever the outline's maximum cost was UNKNOWN). Unchanged: `getCost()` is the outline's cost (the
    search's cell cost), the radius footprint branch, inflation. How: the vertices are oriented once (the same
    expressions as `footprintCostAtPose`) and passed to `footprintCost`; then the interior is checked against a
    summed-area table of the collision cells, built once per checker (shared by its copies, as the core passes the
    checker by value) for each `traverse_unknown` setting: if the polygon's bounding box holds no collision cell the
    pose is free, else each row's spans inside the polygon are counted (O(1) a row). `setCostmap` drops the tables.
    Planning time: unchanged within +-2 % (box goals 1-4 ms, 8 m routes 0.8 and 1.8 s, 44k and 91k expansions);
    paths are bit-identical where nothing lies inside the footprint (the box goals, the sim_box goals A-D with the
    rendered footprint, two 8 m routes). Tests `HybridCore.FootprintCollidesWithObstacleInside`,
    `.FootprintUnknownInsideAndHiddenLethal`, `HybridPlanner.SmallObstacleIsNeverInsideTheFootprint`,
    `.ObstacleInsideFootprintAtStartOrGoal`.
  - `node_basic.hpp`, `types.hpp`, `options.hpp`: namespace and include guard only. Nothing in the core includes
    `options.hpp` (it holds the smoother's and Ceres' parameter structs); it is here because the plan lists it.
- The core's `throw std::runtime_error(...)`s are kept (no costmap, no start/goal, goal or start in collision, a
  node without a collision cost, unknown motion model); the adapter catches them.

## Footprint collision checker: footprint_collision_checker.hpp, footprint_collision_checker.tpp

- Upstream: https://github.com/bmegli/footprint-collision-checker, commit
  `71ff80515f796cb9dbd8b432bd29c9d69ca750de` (2021-02-15), the `footprint-collision-checker` submodule of the
  hybrid-a-star commit above (itself extracted from navigation2's `nav2_costmap_2d` footprint collision checker).
- License: Apache-2.0 (Copyright (c) 2019 Intel Corporation; modified by Shivang Patel and Bartosz Meglicki). Headers
  kept verbatim, plus the DORA_NAV notice. License text: `LICENSE-Apache-2.0`.
- Modifications: namespace `fcc` -> `hybrid_astar`; `LineIterator` from this namespace (was `nav2_util::`); include
  guards `FCC__*` -> `HYBRID_ASTAR__*` (the `.tpp`'s `#error` check follows the new guard name).

## line_iterator.hpp

- Upstream: same submodule and commit as the footprint collision checker (navigation2's `nav2_util/line_iterator.hpp`).
- License: BSD (the 3-clause text its header calls "BSD License 2.0"; Copyright (c) 2012, Willow Garage, Inc.). The
  header is kept verbatim, plus the DORA_NAV notice.
- Modifications: namespace `nav2_util` -> `hybrid_astar`; include guard `NAV2_UTIL__LINE_ITERATOR_HPP_` ->
  `HYBRID_ASTAR__LINE_ITERATOR_HPP_`.

## Upstream behaviour kept as is (not bugs we fixed)

- `NodeSE2::motion_table`, `neutral_cost` and the wavefront heuristic are static: one planner configuration per
  process at a time (each `AStarAlgorithm::createGraph` on a new planner re-initialises the motion table).
- `NodeSE2::computeWavefrontHeuristic` tests the cost of the current cell, not the neighbour's. (Its neighbour
  offsets were a function-local `static`; fixed, see node_se2.hpp above.)
- `backtracePath` returns the path goal-first, without the start node, and `false` for a one-pose path (so a goal
  reached from the start in one step, e.g. a Reeds-Shepp length under 2 sqrt(2) cells, is "not found"; the adapter
  plans such goals itself).
- `getAnalyticPath` samples its Reeds-Shepp curve at even steps (a cusp usually falls between two samples) and skips
  samples on visited nodes (a gap in the path); the adapter finds the cusps on the curve between two poses.
- Poses are `float` map cells, so the Reeds-Shepp word between two consecutive poses can carry ~1e-5 m segments of
  either sign at its ends (the adapter does not read directions there).
- `createPath`'s neighbour getter tests `index < 0` on an unsigned value (a `-Wtype-limits` warning).
