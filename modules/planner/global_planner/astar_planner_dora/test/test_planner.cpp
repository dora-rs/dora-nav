// GlobalPlanner (A* with Nav2 NavFn costs on a nav_costmap::Costmap2D) and PlannerCore (when to plan / replan).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "global_planner.h"
#include "planner_config.h"
#include "cloud_to_scan.h"
#include "costmap_throttle.h"
#include "planner_core.h"
#include "planning_session.h"

using namespace astar_planner;

// The Tracer Mini's planner config of Plan 7 M4 (now rendered by tools/profile; this copy is the golden file).
static const char* const kTracerPlannerJson = "/../../../../tests/golden/tracer_mini/astar_planner_tracer.json";
using nav_costmap::OccupancyGrid;
using nav_costmap::Pose2D;

namespace {
// w x h cells of 0.05 m, origin (0, 0), all free.
OccupancyGrid grid(int w, int h) {
  OccupancyGrid g; g.resolution = 0.05; g.origin_x = 0; g.origin_y = 0; g.width = w; g.height = h;
  g.data.assign(static_cast<size_t>(w) * h, 0);
  return g;
}
// 5 m x 2 m corridor: walls on the first and last rows.
OccupancyGrid corridor() {
  auto g = grid(100, 40);
  for (int x = 0; x < g.width; ++x) { g.at(x, 0) = 100; g.at(x, g.height - 1) = 100; }
  return g;
}
PlannerConfig tracer() {
  PlannerConfig c;
  c.footprint = {{0.09, 0.20}, {0.09, -0.20}, {-0.31, -0.20}, {-0.31, 0.20}};
  c.inflation_radius = 0.55; c.cost_scaling = 3.0; c.goal_tolerance = 0.3; c.replan_period_s = 1.0; c.resample_m = 0.10;
  c.unknown_is_lethal = true;
  return c;
}
int costAt(const GlobalPlanner& p, double x, double y) {
  int mx, my;
  return p.costmap().worldToMap(x, y, mx, my) ? p.costmap().cost(mx, my) : -1;
}
nav_costmap::LaserScan beamAhead(float r) {
  nav_costmap::LaserScan s; s.angle_min = 0; s.angle_increment = 0.01f; s.range_min = 0.15f; s.range_max = 8; s.ranges = {r};
  return s;
}
}  // namespace

TEST(Astar, UnknownIsBlocked) {
  auto g = corridor();
  for (int y = 1; y < g.height - 1; ++y) g.at(50, y) = -1;  // an unknown band across the corridor
  GlobalPlanner tr(tracer(), g);
  const auto r = tr.plan({0.5, 1.0, 0}, 4.5, 1.0);
  EXPECT_FALSE(r.ok); EXPECT_EQ(r.reason, "no_path");
  auto legacy = tracer(); legacy.unknown_is_lethal = false;
  EXPECT_TRUE(GlobalPlanner(legacy, g).plan({0.5, 1.0, 0}, 4.5, 1.0).ok);
}

TEST(Astar, KeepsAwayFromWalls) {  // start and goal 0.45 m from a wall: the path moves to the zero-cost middle
  GlobalPlanner p(tracer(), corridor());
  ASSERT_GT(costAt(p, 2.5, 0.475), 50);
  const auto r = p.plan({0.5, 0.475, 0}, 4.5, 0.475);
  ASSERT_TRUE(r.ok) << r.reason;
  double max_y = 0;
  for (const auto& q : r.poses) max_y = std::max(max_y, q[1]);
  EXPECT_GE(max_y, 0.6);
  int worst_mid = 0;
  for (const auto& q : r.poses) if (q[0] > 1.5 && q[0] < 3.5) worst_mid = std::max(worst_mid, costAt(p, q[0], q[1]));
  EXPECT_LT(worst_mid, 128);
}

// Plan 7 M4 Task 7: the stop zone (footprint + 0.10 m) reaches 0.30 m to the side and has no recovery. The clearance
// band makes cells closer than clearance_radius to an obstacle expensive, so the path takes a wider opening when there
// is one instead of squeezing past obstacles inside the stop zone's reach.
namespace {
// 5 m x 3.5 m; a wall at x = 2.5 with a 0.65 m opening at y = 1.0 and a 1.0 m opening at y = 2.5.
OccupancyGrid twoOpenings() {
  auto g = grid(100, 70);
  for (int y = 0; y < g.height; ++y) {
    const double wy = (y + 0.5) * 0.05;
    if (std::fabs(wy - 1.0) > 0.325 && std::fabs(wy - 2.5) > 0.5) g.at(50, y) = 100;
  }
  return g;
}
double maxY(const PlanResult& r) { double m = -1; for (const auto& q : r.poses) m = std::max(m, q[1]); return m; }
}  // namespace

TEST(Astar, ClearanceBandPrefersTheWiderOpening) {
  const auto plain = GlobalPlanner(tracer(), twoOpenings()).plan({1.0, 1.0, 0}, 4.0, 1.0);
  ASSERT_TRUE(plain.ok) << plain.reason;
  EXPECT_LT(maxY(plain), 1.5);  // NavFn costs alone: through the narrow opening, 0.325 m from its edges
  auto c = tracer(); c.clearance_radius = 0.35; c.clearance_penalty = 1000;
  const auto band = GlobalPlanner(c, twoOpenings()).plan({1.0, 1.0, 0}, 4.0, 1.0);
  ASSERT_TRUE(band.ok) << band.reason;
  EXPECT_GT(maxY(band), 2.0);   // with the band: round through the 1.0 m opening
}

TEST(Astar, ClearanceBandStillReachesGoalsNearObstacles) {  // a goal 0.15 m from a wall is still reached
  auto c = tracer(); c.clearance_radius = 0.30; c.clearance_penalty = 1000;
  GlobalPlanner p(c, corridor());
  const auto r = p.plan({0.5, 1.0, 0}, 3.0, 0.2);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_DOUBLE_EQ(r.poses.back()[1], 0.2);
}

TEST(Astar, PassesGapWiderThanInscribed) {
  auto g = grid(100, 60);
  for (int y = 0; y < g.height; ++y) if (y < 27 || y >= 33) g.at(50, y) = 100;  // a wall with a 0.30 m gap
  GlobalPlanner p(tracer(), g);
  const auto r = p.plan({1.0, 1.5, 0}, 4.0, 1.5);
  ASSERT_TRUE(r.ok) << r.reason;
}

TEST(Astar, EndsAtExactGoal) {
  GlobalPlanner p(tracer(), corridor());
  const auto r = p.plan({0.51, 1.02, 0}, 3.033, 1.071);
  ASSERT_TRUE(r.ok);
  EXPECT_DOUBLE_EQ(r.poses.back()[0], 3.033); EXPECT_DOUBLE_EQ(r.poses.back()[1], 1.071);
  EXPECT_DOUBLE_EQ(r.poses.front()[0], 0.51); EXPECT_DOUBLE_EQ(r.poses.front()[1], 1.02);
  for (size_t i = 1; i < r.poses.size(); ++i)
    EXPECT_LE(std::hypot(r.poses[i][0] - r.poses[i - 1][0], r.poses[i][1] - r.poses[i - 1][1]), 0.10 + 1e-9);
}

TEST(Astar, GoalNearObstacleSnapsWithinTolerance) {
  auto g = corridor(); g.at(60, 20) = 100;  // goal exactly on a lethal cell
  GlobalPlanner p(tracer(), g);
  const auto r = p.plan({0.5, 1.0, 0}, 3.025, 1.025);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_LE(std::hypot(r.poses.back()[0] - 3.025, r.poses.back()[1] - 1.025), 0.3);
  EXPECT_LT(costAt(p, r.poses.back()[0], r.poses.back()[1]), 253);
}

TEST(Astar, GoalBlockedBeyondTolerance) {
  auto g = corridor();
  for (int y = 10; y < 30; ++y) for (int x = 50; x < 70; ++x) g.at(x, y) = 100;  // 1 m x 1 m block
  GlobalPlanner p(tracer(), g);
  const auto r = p.plan({0.5, 1.0, 0}, 3.0, 1.0);
  EXPECT_FALSE(r.ok); EXPECT_EQ(r.reason, "goal_blocked");
}

TEST(Astar, StartNearWallSnapsToFreeCell) {  // the original node moved a blocked start to the nearest free cell
  PlannerConfig legacy; std::string err;
  ASSERT_TRUE(loadPlannerConfig(std::string(ASTAR_PLANNER_DIR) + "/config/astar_planner_config.json", legacy, err)) << err;
  GlobalPlanner p(legacy, corridor());
  ASSERT_GE(costAt(p, 2.0, 0.12), 253);  // 0.1 m from the wall cell: every neighbour is inside the 0.2 m radius too
  ASSERT_GE(costAt(p, 2.0, 0.17), 253);
  const auto r = p.plan({2.0, 0.12, 0}, 4.0, 1.0);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_DOUBLE_EQ(r.poses.front()[0], 2.0); EXPECT_DOUBLE_EQ(r.poses.front()[1], 0.12);
}

TEST(Astar, StartInLethalIsError) {
  GlobalPlanner p(tracer(), corridor());
  EXPECT_EQ(p.plan({2.0, 0.025, 0}, 4.0, 1.0).reason, "start_in_lethal");
}

TEST(Astar, StartOffMapIsError) {
  GlobalPlanner p(tracer(), corridor());
  const auto r = p.plan({-1.0, 1.0, 0}, 3.0, 1.0);
  EXPECT_FALSE(r.ok); EXPECT_EQ(r.reason, "start_off_map");
  EXPECT_EQ(p.plan({0.5, 1.0, 0}, 30.0, 1.0).reason, "goal_off_map");
}

TEST(PlannerCore, GoalBeforePosePlansOnFirstPose) {
  GlobalPlanner p(tracer(), corridor());
  PlannerCore c(p, 1.0);
  c.onGoal(0.0, "g1", 4.0, 1.0);
  EXPECT_FALSE(c.tick(0.1));
  c.onPose(0.2, {0.5, 1.0, 0});
  const auto out = c.tick(0.2);
  ASSERT_TRUE(out);
  const auto j = nlohmann::json::parse(*out);
  EXPECT_EQ(j["goal_id"], "g1"); EXPECT_FALSE(j["error"].get<bool>()); EXPECT_GT(j["poses"].size(), 2u);
  EXPECT_EQ(j["header"]["frame_id"], "map");
  EXPECT_FALSE(c.tick(0.5));  // not due before replan_period_s
  EXPECT_TRUE(c.tick(1.25));
}

TEST(PlannerCore, ReplansAroundNewObstacle) {
  GlobalPlanner p(tracer(), corridor());
  PlannerCore c(p, 1.0);
  c.onPose(0.0, {0.5, 1.025, 0}); c.onGoal(0.0, "g1", 4.5, 1.025);
  ASSERT_TRUE(c.tick(0.0));
  p.onScan({0.5, 1.025, 0}, beamAhead(2.0f));  // a hit at (2.5, 1.025) on the straight path
  const auto out = c.tick(1.0);
  ASSERT_TRUE(out);
  const auto j = nlohmann::json::parse(*out);
  ASSERT_FALSE(j["error"].get<bool>());
  for (const auto& q : j["poses"]) EXPECT_GT(std::hypot(q["x"].get<double>() - 2.525, q["y"].get<double>() - 1.025), 0.09);
}

TEST(PlannerCore, FailureClearsObstaclesThenRetries) {  // a stale obstacle mark must not block forever
  GlobalPlanner p(tracer(), corridor());
  for (int k = 0; k < 40; ++k) {  // a wall of marks across the corridor at x = 2.5
    nav_costmap::LaserScan s = beamAhead(static_cast<float>(std::hypot(2.0, k * 0.05 - 0.975)));
    s.angle_min = static_cast<float>(std::atan2(k * 0.05 - 0.975, 2.0));
    p.onScan({0.5, 1.0, 0}, s);
  }
  PlannerCore c(p, 1.0);
  c.onPose(0.0, {0.5, 1.0, 0}); c.onGoal(0.0, "g1", 4.5, 1.0);
  const auto out = c.tick(0.0);
  ASSERT_TRUE(out);
  EXPECT_FALSE(nlohmann::json::parse(*out)["error"].get<bool>());
}

TEST(PlannerCore, CancelStopsReplanning) {
  GlobalPlanner p(tracer(), corridor());
  PlannerCore c(p, 1.0);
  c.onPose(0.0, {0.5, 1.0, 0}); c.onGoal(0.0, "g1", 4.0, 1.0);
  ASSERT_TRUE(c.tick(0.0));
  c.onCancel(0.5);
  EXPECT_FALSE(c.tick(1.5)); EXPECT_FALSE(c.tick(3.0));
  c.onGoal(3.1, "g2", 3.0, 1.0);
  EXPECT_TRUE(c.tick(3.1));
}

TEST(PlannerCore, GoalEndedStopsReplanning) {
  GlobalPlanner p(tracer(), corridor());
  PlannerCore c(p, 1.0);
  c.onPose(0.0, {0.5, 1.0, 0}); c.onGoal(0.0, "g1", 4.0, 1.0);
  ASSERT_TRUE(c.tick(0.0));
  c.onGoalEnded(0.5, "other");
  EXPECT_TRUE(c.tick(1.0));
  c.onGoalEnded(1.5, "g1");
  EXPECT_FALSE(c.tick(2.5));
}

TEST(PlannerConfig, DefaultKeepsLegacyBehaviour) {
  PlannerConfig c; std::string err;
  ASSERT_TRUE(loadPlannerConfig(std::string(ASTAR_PLANNER_DIR) + "/config/astar_planner_config.json", c, err)) << err;
  EXPECT_EQ(c.map_yaml, "../maps/pgm/map.yaml");
  EXPECT_DOUBLE_EQ(c.robot_radius, 0.2); EXPECT_DOUBLE_EQ(c.inflation_radius, 0.2);
  EXPECT_FALSE(c.unknown_is_lethal); EXPECT_DOUBLE_EQ(c.replan_period_s, 0.0); EXPECT_DOUBLE_EQ(c.resample_m, 0.3);
  PlannerConfig t;
  ASSERT_TRUE(loadPlannerConfig(std::string(ASTAR_PLANNER_DIR) + kTracerPlannerJson, t, err)) << err;
  EXPECT_EQ(t.footprint.size(), 4u); EXPECT_TRUE(t.unknown_is_lethal); EXPECT_DOUBLE_EQ(t.inflation_radius, 0.55);
  EXPECT_DOUBLE_EQ(t.goal_tolerance, 0.3); EXPECT_DOUBLE_EQ(t.replan_period_s, 1.0); EXPECT_DOUBLE_EQ(t.resample_m, 0.10);
  EXPECT_DOUBLE_EQ(t.clearance_radius, 0.35); EXPECT_DOUBLE_EQ(t.clearance_penalty, 1000);
  EXPECT_DOUBLE_EQ(c.clearance_radius, 0.0);
}

// Task 5 step 5: the formal map with the Tracer config (skipped when this machine does not have the map).
TEST(PlannerGarage, InspectionLegs) {  // garage_20261121 points (user-confirmed 2026-11-21)
  PlannerConfig c; std::string err;
  ASSERT_TRUE(loadPlannerConfig(std::string(ASTAR_PLANNER_DIR) + kTracerPlannerJson, c, err)) << err;
  OccupancyGrid g;
  if (!nav_costmap::loadMapYaml(c.map_yaml, g, err)) GTEST_SKIP() << "formal map not on this machine: " << err;
  GlobalPlanner p(c, g);
  struct Leg { const char* name; Pose2D from; double gx, gy; };
  for (const Leg& l : {Leg{"P5->P", {0.0, 0.0, 0}, 0.0, 1.0}, Leg{"P->Q", {0.0, 1.0, 0}, 1.5, 1.5},
                       Leg{"Q->R", {1.5, 1.5, 0}, 3.0, 0.5}, Leg{"Q->P5", {1.5, 1.5, 0}, 0.0, 0.0}, Leg{"R->P5", {3.0, 0.5, 0}, 0.0, 0.0}}) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = p.plan(l.from, l.gx, l.gy);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ASSERT_TRUE(r.ok) << l.name << ": " << r.reason;
    double len = 0; int worst = 0;
    for (size_t i = 1; i < r.poses.size(); ++i) len += std::hypot(r.poses[i][0] - r.poses[i - 1][0], r.poses[i][1] - r.poses[i - 1][1]);
    for (const auto& q : r.poses) worst = std::max(worst, costAt(p, q[0], q[1]));
    std::printf("  %-9s length %.2f m (straight %.2f), %zu points, %.1f ms, max cost on path %d\n", l.name, len,
                std::hypot(l.gx - l.from.x, l.gy - l.from.y), r.poses.size(), ms, worst);
    EXPECT_LT(worst, 253);
  }
}

TEST(PlannerCore, costmap_throttle_caps_rate_and_resends) {
  {  // hash changes every call, called every 0.2 s for 10 s: at most 1 Hz (+ the first call)
    CostmapThrottle th(1.0, 5.0);
    int n = 0; uint64_t h = 0;
    for (int i = 0; i <= 50; ++i) {
      const double t = 0.2 * i;
      if (th.due(t, ++h)) { ++n; th.sent(t, h); }
      if (i == 0) EXPECT_EQ(n, 1);  // the first call is due
    }
    EXPECT_LE(n, 11);
    EXPECT_GE(n, 9);
  }
  {  // hash never changes: only resent every >= 5 s
    CostmapThrottle th(1.0, 5.0);
    std::vector<double> sent;
    for (int i = 0; i <= 200; ++i) {
      const double t = 0.1 * i;
      if (th.due(t, 42)) { sent.push_back(t); th.sent(t, 42); }
    }
    ASSERT_GE(sent.size(), 3u);
    EXPECT_EQ(sent.front(), 0.0);
    for (size_t i = 1; i < sent.size(); ++i) EXPECT_GE(sent[i] - sent[i - 1], 5.0 - 1e-9);
  }
  {  // a change right after a send waits for min_period, then goes out
    CostmapThrottle th(1.0, 5.0);
    ASSERT_TRUE(th.due(0, 1)); th.sent(0, 1);
    EXPECT_FALSE(th.due(0.5, 2));
    EXPECT_TRUE(th.due(1.0, 2));
  }
}

TEST(PlannerCore, costmap_timing_reports_once_per_window) {
  CostmapTiming tm(60.0);
  CostmapTiming::Stats st;
  int reports = 0;
  // 30 events/s for 150 s: reports at t=60 and t=120 only
  for (int i = 0; i < 30 * 150; ++i) {
    const double t = i / 30.0;
    const double ms = (i == 100) ? 7.0 : 1.0;
    if (tm.add(t, ms, st)) {
      ++reports;
      if (reports == 1) { EXPECT_DOUBLE_EQ(st.max_ms, 7.0); EXPECT_EQ(st.count, 1801ul); EXPECT_NEAR(st.mean_ms, 1.0, 0.01); }
      if (reports == 2) EXPECT_DOUBLE_EQ(st.max_ms, 1.0);  // window was reset
    }
  }
  EXPECT_EQ(reports, 2);
  CostmapTiming quiet(60.0);
  for (int i = 0; i < 59; ++i) EXPECT_FALSE(quiet.add(i, 1.0, st));
}
TEST(PlannerCore, CancelNamingAnEarlierGoalKeepsPlanning) {   // review 2026-11-29 (Codex)
  GlobalPlanner p(tracer(), corridor());
  PlannerCore c(p, 1.0);
  c.onPose(0.0, {0.5, 1.0, 0}); c.onGoal(0.0, "g2", 4.0, 1.0);
  ASSERT_TRUE(c.tick(0.0));
  EXPECT_FALSE(c.onCancel(0.5, "g1"));
  EXPECT_TRUE(c.tick(1.0));
  EXPECT_TRUE(c.onCancel(1.2, "g2"));
  EXPECT_FALSE(c.tick(2.5));
  c.onGoal(3.0, "g3-r1", 4.0, 1.0);
  ASSERT_TRUE(c.tick(3.0));
  EXPECT_TRUE(c.onCancel(3.2, "g3"));      // the goal's resend
  EXPECT_FALSE(c.tick(4.5));
}

namespace {
nlohmann::json executionMeta(const std::string& id) {
  return {{"robot_id","r1"},{"resource","base"},{"task_id","task-A"},{"backend_goal_id",id},
          {"backend_instance","nav-instance"},{"control_epoch","2"},{"boot_id","boot-A"},
          {"hard_deadline_ns","1000000000"},{"limits",{{"linear_speed_m_s",0.2},{"angular_speed_rad_s",0.3}}}};
}
}

TEST(PlannerCore, ExecutionReplayDoesNotReplanAndCancelUsesExactContext) {
  GlobalPlanner p(tracer(), corridor()); PlannerCore c(p, 0.0);
  const auto execution = executionMeta("dock-r2");
  c.onPose(0.0, {0.5, 1.0, 0});
  ASSERT_TRUE(c.onGoal(0.0, "dock-r2", 4.0, 1.0, execution));
  auto path=c.tick(0.0); ASSERT_TRUE(path);
  EXPECT_EQ(nlohmann::json::parse(*path).at("execution"), execution);
  EXPECT_FALSE(c.onGoal(0.1, "dock-r2", 4.0, 1.0, execution));
  EXPECT_FALSE(c.tick(0.1));
  EXPECT_FALSE(c.onGoal(0.2, "dock-r2", 3.0, 1.0, execution));
  auto wrong=execution; wrong["control_epoch"]="1";
  EXPECT_FALSE(c.onCancel(0.3,"dock-r2",wrong));
  EXPECT_FALSE(c.onCancel(0.3,"dock",execution));
  EXPECT_TRUE(c.onCancel(0.4,"dock-r2",execution));
  EXPECT_FALSE(c.onGoal(0.5,"dock-r2",4.0,1.0,execution));
}

TEST(PlannerCore, ExecutionCancelBeforeGoalPreventsDelayedAdmission) {
  GlobalPlanner p(tracer(),corridor());PlannerCore c(p,0.0);
  auto a=executionMeta("A");auto b=executionMeta("B");
  ASSERT_TRUE(c.onGoal(0,"B",4,1,b));
  EXPECT_FALSE(c.onCancel(0.1,"A",a));
  EXPECT_FALSE(c.onGoal(0.2,"A",3,1,a));
}

TEST(PlannerCore, ExecutionIgnoresUnscopedTerminalStatus) {
  GlobalPlanner p(tracer(),corridor());PlannerCore c(p,1.0);auto e=executionMeta("A");
  c.onPose(0,{0.5,1.0,0});ASSERT_TRUE(c.onGoal(0,"A",4,1,e));ASSERT_TRUE(c.tick(0));
  c.onGoalEnded(0.1,"A");
  EXPECT_TRUE(c.tick(1.0));
  c.onGoalEnded(1.1,"A",e);
  EXPECT_FALSE(c.tick(2.0));
}

namespace {
using nav_costmap::LaserScan;

PlannerConfig reviewConfig() {
  PlannerConfig config;
  config.v2 = true;
  config.inflation_radius = 0;
  config.goal_tolerance = 0;
  return config;
}

struct ReviewSession {
  ReviewSession(const PlannerConfig& config, const OccupancyGrid& map)
      : planner(config, map), core(planner, 0), session(planner, core) {}

  std::optional<Reply> input(double t, const char* port, const std::string& wire = {}) {
    return session.input(t, port, wire.data(), wire.size());
  }
  std::optional<Reply> json(double t, const char* port, const Json& body) {
    return input(t, port, body.dump());
  }
  std::optional<Reply> scan(double t, const LaserScan& scan) {
    return input(t, "scan", nav_costmap::serializeScan(scan));
  }

  GlobalPlanner planner;
  PlannerCore core;
  PlanningSession session;
};

Json reviewPose(unsigned seq, double x, double y) {
  return {{"header", {{"generation", 1u}, {"header_seq", seq}}},
          {"pose", {{"position", {{"x", x}, {"y", y}}},
                    {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}}}};
}

Json reviewStatus(unsigned seq, const char* state = "converged", const char* validity = "ok") {
  return {{"schema", "hdl.localization_status/v1"}, {"generation", 1u}, {"state", state},
          {"header", {{"frame_id", "none"}, {"header_seq", seq}, {"validity", validity}}}};
}

Json reviewGoal(const std::string& id, double x, double y) {
  return {{"id", id}, {"x", x}, {"y", y}, {"execution", executionMeta(id)}};
}

void expectFailure(const std::optional<Reply>& reply, const char* reason, bool attempted = false) {
  ASSERT_TRUE(reply);
  EXPECT_EQ(reply->status.at("success"), false);
  EXPECT_EQ(reply->status.at("attempted"), attempted);
  EXPECT_EQ(reply->status.at("reason"), reason);
  EXPECT_TRUE(reply->path.is_null());
  for (auto key : {"waypoints", "key_count", "length_m", "weighted_cost"})
    EXPECT_EQ(reply->status.at(key), 0) << key;
}

void expectSuccess(const std::optional<Reply>& reply, const Json& goal) {
  ASSERT_TRUE(reply);
  ASSERT_EQ(reply->status.at("success"), true) << reply->status;
  EXPECT_EQ(reply->status.at("attempted"), true);
  EXPECT_EQ(reply->status.at("goal_id"), goal.at("id"));
  EXPECT_EQ(reply->status.at("execution"), goal.at("execution"));
  ASSERT_TRUE(reply->path.is_object());
  EXPECT_EQ(reply->path.at("goal_id"), goal.at("id"));
  EXPECT_EQ(reply->path.at("execution"), goal.at("execution"));
  EXPECT_EQ(reply->path.at("plan_id"), reply->status.at("plan_id"));
}

void startPairedGoal(ReviewSession& session) {
  EXPECT_FALSE(session.json(0.0, "pose", reviewPose(1, .525, .025)));
  EXPECT_FALSE(session.json(0.1, "loc_status", reviewStatus(1)));
  const auto goal = reviewGoal("old", 3.025, .025);
  expectSuccess(session.json(0.2, "goal", goal), goal);
}

LaserScan emptyEcho() {
  const float xyzi[] = {1.f, 0.f, 0.f, 0.f};  // Below the default height window.
  return nav_costmap::cloudToScan(0, xyzi, 1, nav_costmap::ScanParams{});
}

struct ReviewMapFiles {
  ReviewMapFiles() {
    auto name = (std::filesystem::temp_directory_path() / "astar-map-review-XXXXXX").string();
    if (!mkdtemp(name.data())) throw std::runtime_error("could not create test map directory");
    dir = name;
    std::ofstream(dir / "map.yaml")
        << "image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n"
           "negate: 0\nfree_thresh: 0.196\noccupied_thresh: 0.65\n";
    std::ofstream(dir / "map_set.yml")
        << "frame_id: map\nsource: synthetic\nstamp_ns: 1\nkeyframes: 1\n"
           "map.yaml: map.yaml\nmap.pgm: map.pgm\nmap.pcd: map.pcd\n";
    std::ofstream(dir / "map.pcd")
        << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
           "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n0 0 0\n";
  }

  ~ReviewMapFiles() {
    std::error_code error;
    std::filesystem::remove_all(dir, error);
  }

  void writePgm(int w, int h, size_t count) const {
    std::ofstream out(dir / "map.pgm", std::ios::binary);
    out << "P5\n" << w << ' ' << h << "\n255\n" << std::string(count, char(254));
    ASSERT_TRUE(out);
  }

  std::filesystem::path dir;
};

double spacing(const Point& a, const Point& b) {
  return std::hypot(a[0] - b[0], a[1] - b[1]);
}

void expectPathGeometry(const PlanResult& result, Point first, Point last) {
  ASSERT_TRUE(result.ok) << result.reason;
  ASSERT_FALSE(result.poses.empty());
  EXPECT_EQ(result.poses.front(), first);
  EXPECT_EQ(result.poses.back(), last);
  EXPECT_LE(result.poses.size(), 100000u);
  ASSERT_FALSE(result.keys.empty());
  EXPECT_EQ(result.keys.front(), 0u);
  EXPECT_EQ(result.keys.back(), result.poses.size() - 1);
  for (size_t i = 1; i < result.keys.size(); ++i) EXPECT_LT(result.keys[i - 1], result.keys[i]);
  EXPECT_TRUE(std::binary_search(result.keys.begin(), result.keys.end(), result.access));
}

void expectSpacing(const PlanResult& result, double interval) {
  for (size_t i = 1; i < result.poses.size(); ++i)
    EXPECT_LE(spacing(result.poses[i - 1], result.poses[i]), interval + 1e-10) << i;
}
}  // namespace

TEST(PlanningSessionReview, NoEchoCompletesWithoutClearingObstacle) {
  auto config = reviewConfig();
  config.require_loc_status = true;
  config.replan_changes = true;
  ReviewSession session(config, grid(100, 40));
  ASSERT_NO_FATAL_FAILURE(startPairedGoal(session));

  const auto inf = std::numeric_limits<float>::infinity();
  auto sideHit = beamAhead(1.f);
  sideHit.angle_min = 1.5707963f;
  sideHit.ranges.push_back(inf);
  EXPECT_FALSE(session.scan(0.3, sideHit));
  ASSERT_EQ(costAt(session.planner, .525, 1.025), nav_costmap::kLethal);
  const auto marked = session.planner.costmap().costs();

  const auto noEcho = emptyEcho();
  ASSERT_FALSE(noEcho.ranges.empty());
  EXPECT_TRUE(std::all_of(noEcho.ranges.begin(), noEcho.ranges.end(), [inf](float r) { return r == inf; }));
  EXPECT_FALSE(session.scan(0.4, noEcho));
  EXPECT_EQ(session.planner.costmap().costs(), marked);
  const auto next = reviewGoal("next", 3.525, .025);
  expectSuccess(session.json(0.5, "goal", next), next);

  double t = 0.6;
  unsigned seq = 2;
  for (float invalid : {std::numeric_limits<float>::quiet_NaN(), -inf, 9.f}) {
    auto bad = noEcho;
    bad.ranges[0] = invalid;
    expectFailure(session.scan(t, bad), "scan_unavailable");
    EXPECT_FALSE(session.json(t + .01, "loc_status", reviewStatus(seq)));
    EXPECT_FALSE(session.scan(t + .02, noEcho));  // Queued without a matching pose.
    expectSuccess(session.json(t + .03, "pose", reviewPose(seq, .525, .025)), next);
    EXPECT_EQ(session.planner.costmap().costs(), marked);
    t += .4;
    ++seq;
  }
}

TEST(PlannerMapReview, LargeP5IsAcceptedOnlyByV1) {
  ReviewMapFiles files;
  PlannerConfig config;
  config.map_yaml = (files.dir / "map.yaml").string();
  OccupancyGrid map;
  std::string error;

  config.v2 = true;
  ASSERT_NO_FATAL_FAILURE(files.writePgm(4, 3, 12));
  ASSERT_TRUE(loadPlannerMap(config, map, error)) << error;

  constexpr int side = 2100;
  ASSERT_NO_FATAL_FAILURE(files.writePgm(side, side, side * side));
  ASSERT_TRUE(nav_costmap::loadMapYaml(config.map_yaml, map, error)) << error;
  EXPECT_FALSE(loadPlannerMap(config, map, error));
  for (auto text : {"v2", "4410000", "4194304"})
    EXPECT_NE(error.find(text), std::string::npos) << error;

  config.v2 = false;
  ASSERT_TRUE(loadPlannerMap(config, map, error)) << error;
  EXPECT_EQ(map.width, side);
  EXPECT_EQ(map.height, side);
  EXPECT_DOUBLE_EQ(map.resolution, .05);
  ASSERT_EQ(map.data.size(), 4410000u);
  EXPECT_TRUE(std::all_of(map.data.begin(), map.data.end(), [](int8_t cell) { return cell == 0; }));
}

TEST(PlannerMapReview, RejectsInvalidDimensionsAndTruncatedPixelsInBothVersions) {
  ReviewMapFiles files;
  PlannerConfig config;
  config.map_yaml = (files.dir / "map.yaml").string();
  OccupancyGrid map;
  std::string error;
  for (bool v2 : {false, true}) {
    config.v2 = v2;
    ASSERT_NO_FATAL_FAILURE(files.writePgm(65537, 1, 3));
    EXPECT_FALSE(loadPlannerMap(config, map, error));
    EXPECT_NE(error.find("P5 dimensions/maxval"), std::string::npos) << error;
    ASSERT_NO_FATAL_FAILURE(files.writePgm(4, 3, 11));
    EXPECT_FALSE(loadPlannerMap(config, map, error));
    EXPECT_NE(error.find("pixel length"), std::string::npos) << error;
  }
}

TEST(AstarReview, OversizeResamplingFailsInPlannerAndSession) {
  auto config = reviewConfig();
  config.resample_m = .001;
  ReviewSession session(config, grid(2240, 1));
  const auto result = session.planner.plan({.525, .025, 0}, 110.525, .025);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "unsafe_or_oversize_path");
  EXPECT_TRUE(result.poses.empty());
  EXPECT_TRUE(result.keys.empty());
  EXPECT_EQ(result.access, 0u);

  EXPECT_FALSE(session.json(0, "pose", reviewPose(1, .525, .025)));
  expectFailure(session.json(.1, "goal", reviewGoal("long", 110.525, .025)), "unsafe_or_oversize_path", true);
}

TEST(AstarReview, SamplesTurnsAndPreservesRawPolylineWhenSmoothingIsOff) {
  auto map = grid(24, 16);
  map.resolution = .125;
  for (int y = 0; y < 9; ++y) map.at(9, y) = 100;
  const Point first{.3125, .3125}, last{2.1875, .3125};
  auto config = reviewConfig();
  config.resample_m = .04;
  const auto smooth = GlobalPlanner(config, map).plan({first[0], first[1], 0}, last[0], last[1]);
  ASSERT_NO_FATAL_FAILURE(expectPathGeometry(smooth, first, last));
  EXPECT_GT(smooth.keys.size(), 2u);
  expectSpacing(smooth, config.resample_m);

  config.smoothing = false;
  const auto raw = GlobalPlanner(config, map).plan({first[0], first[1], 0}, last[0], last[1]);
  ASSERT_NO_FATAL_FAILURE(expectPathGeometry(raw, first, last));
  EXPECT_LT(raw.poses.size(), smooth.poses.size());
  ASSERT_GE(raw.poses.size(), 2u);
  EXPECT_GT(spacing(raw.poses[0], raw.poses[1]), config.resample_m);
  for (const auto& pose : raw.poses) {
    EXPECT_DOUBLE_EQ(std::fmod(pose[0], map.resolution), .0625);
    EXPECT_DOUBLE_EQ(std::fmod(pose[1], map.resolution), .0625);
  }
}

TEST(AstarReview, UnsafeSimplifiedPolylineFallsBackAndResamples) {
  // This binary-exact scale makes the collinearity tolerance merge the detour
  // into a straight segment through the occupied cell.
  constexpr double cell = 0x1p-18;
  auto map = grid(5, 3);
  map.resolution = cell;
  map.at(2, 1) = 100;
  const Point first{.5 * cell, 1.5 * cell}, last{4.5 * cell, 1.5 * cell};

  auto config = reviewConfig();
  config.smoothing = false;
  config.resample_m = cell / 2;
  const GlobalPlanner raw_planner(config, map);
  const auto raw = raw_planner.plan({first[0], first[1], 0}, last[0], last[1]);
  ASSERT_NO_FATAL_FAILURE(expectPathGeometry(raw, first, last));
  ASSERT_GT(raw.poses.size(), 2u);
  ASSERT_TRUE(raw_planner.safe(raw.poses, raw.access));
  ASSERT_FALSE(raw_planner.safe({first, last}));

  double widest = 0;
  size_t expected_points = 1;
  for (size_t i = 1; i < raw.poses.size(); ++i) {
    const double length = spacing(raw.poses[i - 1], raw.poses[i]);
    widest = std::max(widest, length);
    expected_points += static_cast<size_t>(std::ceil(length / config.resample_m));
  }
  ASSERT_GT(widest, config.resample_m);
  ASSERT_LT(expected_points, 100000u);

  config.smoothing = true;
  const GlobalPlanner planner(config, map);
  const auto result = planner.plan({first[0], first[1], 0}, last[0], last[1]);
  ASSERT_NO_FATAL_FAILURE(expectPathGeometry(result, first, last));
  EXPECT_TRUE(planner.safe(result.poses, result.access));
  EXPECT_GT(result.poses.size(), raw.poses.size());
  EXPECT_EQ(result.poses.size(), expected_points);
  expectSpacing(result, config.resample_m);
}

TEST(AstarReview, ResamplingKeepsSnappedStartAsAKey) {
  auto map = grid(24, 16);
  map.resolution = .125;
  map.at(4, 4) = 100;
  auto config = reviewConfig();
  config.robot_radius = config.inflation_radius = .15;
  config.goal_tolerance = .3;
  config.resample_m = .04;
  const Point first{.6875, .5625}, last{2.1875, .5625};
  const auto result = GlobalPlanner(config, map).plan({first[0], first[1], 0}, last[0], last[1]);
  ASSERT_NO_FATAL_FAILURE(expectPathGeometry(result, first, last));
  ASSERT_GT(result.access, 0u);
  EXPECT_EQ(result.poses[result.access], (Point{.8125, .5625}));
  expectSpacing(result, config.resample_m);
}

class PlanningPairReview : public testing::TestWithParam<bool> {
 protected:
  PlannerConfig config() const {
    auto c = reviewConfig();
    c.require_loc_status = true;
    c.replan_changes = GetParam();
    return c;
  }
};

TEST_P(PlanningPairReview, MessageOrdersAgreeWithAndWithoutABlockingScan) {
  for (bool blocked : {false, true}) {
    for (bool statusFirst : {false, true}) {
      SCOPED_TRACE(testing::Message() << "blocked=" << blocked << " statusFirst=" << statusFirst);
      ReviewSession session(config(), grid(100, 1));
      ASSERT_NO_FATAL_FAILURE(startPairedGoal(session));
      const auto pose = reviewPose(2, .525, .025);
      const auto status = reviewStatus(2);
      const auto goal = reviewGoal("queued", 3.525, .025);
      EXPECT_FALSE(statusFirst ? session.json(.3, "loc_status", status) : session.json(.3, "pose", pose));
      EXPECT_FALSE(session.scan(.4, blocked ? beamAhead(1.f) : beamAhead(5.f)));
      EXPECT_FALSE(session.json(.5, "goal", goal));
      const auto matched = statusFirst ? session.json(.6, "pose", pose) : session.json(.6, "loc_status", status);
      if (blocked) {
        ASSERT_NO_FATAL_FAILURE(expectFailure(matched, "no_path", true));
        EXPECT_EQ(matched->status.at("goal_id"), goal.at("id"));
        EXPECT_EQ(matched->status.at("execution"), goal.at("execution"));
        EXPECT_EQ(costAt(session.planner, 1.525, .025), nav_costmap::kLethal);
      } else {
        expectSuccess(matched, goal);
      }
      EXPECT_FALSE(session.input(.7, "tick"));
    }
  }
}

TEST_P(PlanningPairReview, ExpiredScanCannotProjectOrRestoreTheGoal) {
  ReviewSession session(config(), grid(100, 1));
  ASSERT_NO_FATAL_FAILURE(startPairedGoal(session));
  const auto goal = reviewGoal("queued", 3.525, .025);
  EXPECT_FALSE(session.json(.3, "loc_status", reviewStatus(2)));
  EXPECT_FALSE(session.scan(.4, beamAhead(1.f)));
  EXPECT_FALSE(session.json(.5, "goal", goal));
  expectFailure(session.input(1.41, "tick"), "scan_unavailable");
  EXPECT_FALSE(session.json(1.5, "pose", reviewPose(2, .525, .025)));
  EXPECT_EQ(costAt(session.planner, 1.525, .025), nav_costmap::kFree);
  expectSuccess(session.scan(1.6, beamAhead(5.f)), goal);
  EXPECT_FALSE(session.input(1.7, "tick"));
}

TEST_P(PlanningPairReview, LocalizationErrorsTakePrecedenceOverWaiting) {
  for (const auto& fault :
       {std::pair{"lost", "loc_lost"}, std::pair{"reset", "loc_reset"}, std::pair{"converged", "loc_invalid"}}) {
    SCOPED_TRACE(fault.second);
    ReviewSession session(config(), grid(100, 1));
    ASSERT_NO_FATAL_FAILURE(startPairedGoal(session));
    EXPECT_FALSE(session.json(.3, "loc_status", reviewStatus(2)));
    EXPECT_FALSE(session.scan(.4, beamAhead(1.f)));
    EXPECT_FALSE(session.json(.5, "goal", reviewGoal("queued", 3.525, .025)));
    expectFailure(session.json(.6, "loc_status", reviewStatus(2, fault.first, "invalid")), fault.second);
    EXPECT_FALSE(session.json(.7, "pose", reviewPose(2, .525, .025)));
    EXPECT_EQ(costAt(session.planner, 1.525, .025), nav_costmap::kFree);
    EXPECT_FALSE(session.input(.8, "tick"));
  }
}

TEST_P(PlanningPairReview, CanceledAndTerminalGoalsStayInactiveAfterMatch) {
  for (bool cancel : {false, true}) {
    SCOPED_TRACE(cancel ? "cancel" : "terminal");
    ReviewSession session(config(), grid(100, 1));
    ASSERT_NO_FATAL_FAILURE(startPairedGoal(session));
    const auto goal = reviewGoal("queued", 3.525, .025);
    EXPECT_FALSE(session.json(.3, "loc_status", reviewStatus(2)));
    EXPECT_FALSE(session.scan(.4, beamAhead(1.f)));
    EXPECT_FALSE(session.json(.5, "goal", goal));
    const auto& execution = goal.at("execution");
    if (cancel)
      EXPECT_FALSE(session.json(.6, "cancel", {{"goal_id", "queued"}, {"execution", execution}}));
    else
      EXPECT_FALSE(session.json(.6, "goal_status", {{"id", "queued"}, {"state", "SUCCEEDED"}, {"execution", execution}}));
    EXPECT_FALSE(session.json(.7, "pose", reviewPose(2, .525, .025)));
    EXPECT_EQ(costAt(session.planner, 1.525, .025), nav_costmap::kLethal);
    EXPECT_FALSE(session.input(.8, "tick"));
  }
}

TEST_P(PlanningPairReview, ReplacementOnlyPlansTheLatestGoal) {
  ReviewSession session(config(), grid(100, 1));
  ASSERT_NO_FATAL_FAILURE(startPairedGoal(session));
  EXPECT_FALSE(session.json(.3, "loc_status", reviewStatus(2)));
  EXPECT_FALSE(session.scan(.4, beamAhead(5.f)));
  EXPECT_FALSE(session.json(.5, "goal", reviewGoal("queued", 3.525, .025)));
  const auto replacement = reviewGoal("replacement", 4.025, .025);
  EXPECT_FALSE(session.json(.6, "goal", replacement));
  expectSuccess(session.json(.7, "pose", reviewPose(2, .525, .025)), replacement);
  EXPECT_FALSE(session.input(.8, "tick"));
}

TEST_P(PlanningPairReview, NoPoseWithoutAnEligibleScanStillReplies) {
  ReviewSession session(config(), grid(100, 1));
  expectFailure(session.json(.1, "goal", reviewGoal("no-pose", 3.525, .025)), "no_pose");
}

INSTANTIATE_TEST_SUITE_P(Policies, PlanningPairReview, testing::Bool(),
                         [](const testing::TestParamInfo<bool>& p) {
                           return p.param ? "OnGoalAndBlocked" : "OnGoal";
                         });
