#include <gtest/gtest.h>

#include "path_smoother_dora/src/message.h"
#include "planning_session.h"
#include "rpp_controller.h"
#include "sim2d.h"
#include "time_parameterization_dora/src/message.h"

namespace {
using Json = nlohmann::json;
using namespace astar_planner;

nav_costmap::OccupancyGrid map() {
  nav_costmap::OccupancyGrid g;
  g.resolution = 0.05;
  g.origin_x = g.origin_y = 0;
  g.width = 120;
  g.height = 80;
  g.data.assign(g.width * g.height, 0);
  return g;
}

PlannerConfig config() {
  PlannerConfig c;
  c.v2 = c.require_loc_status = c.replan_changes = true;
  c.robot_radius = 0.1;
  return c;
}

Json localization(unsigned seq, bool healthy = true) {
  return {{"schema", "hdl.localization_status/v1"},
          {"generation", 1u},
          {"state", healthy ? "converged" : "lost"},
          {"header", {{"frame_id", "none"}, {"header_seq", seq}, {"validity", healthy ? "ok" : "invalid"}}}};
}

struct Pipeline : testing::Test {
  GlobalPlanner planner{config(), map()};
  PlannerCore core{planner, 0};
  PlanningSession session{planner, core};
  smoothing::Settings smoothing{map(), 0.1, 0.3, 0.05, 4, 10000, 50000};
  timing::Config timing{{0.35, 0.5, 0.5, 0.8, 0.3}, 0.05, 50000, 100000};
  Json goal = {{"id", "go"}, {"x", 4.0}, {"y", 1.0}};

  std::optional<Reply> send(std::string port, const Json& j) {
    auto data = j.dump();
    return session.input(1.0, port, data.data(), data.size());
  }
  std::optional<Reply> locate(unsigned seq) {
    send("loc_status", localization(seq));
    return send(
        "pose",
        {{"header", {{"frame_id", "map"}, {"header_seq", seq}, {"generation", 1}}},
         {"pose",
          {{"position", {{"x", 1}, {"y", 1}}}, {"orientation", {{"w", 1}, {"x", 0}, {"y", 0}, {"z", 0}}}}}});
  }
  Reply first() {
    locate(1);
    return send("goal", goal).value();
  }
};

TEST_F(Pipeline, PlannerThroughSmootherAndTimingPreservesIdentity) {
  auto plan = first();
  ASSERT_EQ(plan.status["success"], true);
  auto sm = smoothing::process(smoothing, plan.path.dump());
  ASSERT_EQ(sm.status["success"], true) << sm.status;
  ASSERT_TRUE(sm.path);
  EXPECT_EQ(*sm.path, plan.path);
  auto timed = timing::process(timing, sm.path->dump());
  auto ts = Json::parse(timed.status);
  ASSERT_EQ(ts["success"], true) << ts;
  auto traj = Json::parse(timed.trajectory);
  for (auto k : {"goal_id", "interface_version", "plan_id", "revision"}) {
    EXPECT_EQ(sm.status.at(k), plan.status.at(k));
    EXPECT_EQ(ts.at(k), plan.status.at(k));
    EXPECT_EQ(traj.at(k), plan.status.at(k));
  }
  EXPECT_EQ(traj["header"], plan.path["header"]);
  EXPECT_GT(traj["points"].size(), plan.path["poses"].size());
}

TEST_F(Pipeline, RejectMalformedV2WithoutRelaxingV1) {
  auto path = first().path;
  for (auto extra : {Json{{"revision", -1}}, Json{{"plan_id", 42}}, Json{{"key_waypoints", {0, 9999}}},
                     Json{{"interface_version", 3}}, Json{{"replan_seq", 42}}}) {
    auto bad = path;
    bad.update(extra);
    EXPECT_FALSE(smoothing::process(smoothing, bad.dump()).path);
    EXPECT_TRUE(timing::process(timing, bad.dump()).trajectory.empty());
  }
  auto bad = path;
  bad["poses"][1]["dir"] = -1;
  EXPECT_FALSE(smoothing::process(smoothing, bad.dump()).path);
  EXPECT_TRUE(timing::process(timing, bad.dump()).trajectory.empty());
  path["poses"][1]["x"] = -1;
  auto sm = smoothing::process(smoothing, path.dump());
  EXPECT_FALSE(sm.path);
  EXPECT_EQ(sm.status["reason"], "unsafe_input");
  EXPECT_EQ(sm.status["plan_id"], 1);
}

using pure_pursuit::ControllerParams;
using pure_pursuit::RppController;

void healthyPose(RppController& ctl, double t, unsigned seq) {
  ctl.onPlan(t, "loc_status", localization(seq));
  ASSERT_TRUE(ctl.acceptPose({{"generation", 1u}, {"header_seq", seq}}));
}

ControllerParams params(bool timed = false) {
  ControllerParams p;
  p.plan_input = timed ? "timed_v2" : "astar_v2";
  p.require_loc_status = true;
  p.path_timeout_s = 30;
  p.pose_timeout_s = .5;
  p.scan_timeout_s = 0;
  p.desired_linear_vel = .5;
  p.footprint = {{-.1, -.1}, {.1, -.1}, {.1, .1}, {-.1, .1}};
  return p;
}

TEST_F(Pipeline, LossRequiresFreshMatchingPlanAndLocalization) {
  auto plan = first();
  RppController ctl(params());
  ctl.setGoal(0, "go", 4, 1, {});
  auto tick = [&](double t) { return ctl.update(t, {1, 1, 0}, 0, t); };
  healthyPose(ctl, 0, 1);
  ctl.onPlan(0, "path", plan.path);
  EXPECT_EQ(tick(.01).v, 0);
  ctl.onPlan(.02, "plan_status", plan.status);
  ASSERT_GT(tick(.03).v, 0);
  ctl.onPlan(.04, "loc_status", localization(2, false));
  EXPECT_EQ(tick(.05).v, 0);
  send("loc_status", localization(2, false));
  healthyPose(ctl, .06, 3);
  ctl.onPlan(.06, "plan_status", plan.status);
  ctl.onPlan(.06, "path", plan.path);
  EXPECT_EQ(tick(.07).v, 0);
  auto recovered = locate(3).value();
  ctl.onPlan(.1, "plan_status", recovered.status);
  EXPECT_EQ(tick(.11).v, 0);
  ctl.onPlan(.12, "path", recovered.path);
  EXPECT_GT(tick(.13).v, 0);
  EXPECT_EQ(tick(.62).v, 0);
  healthyPose(ctl, .63, 4);
  EXPECT_EQ(tick(.64).v, 0);
}

TEST_F(Pipeline, FailedReplanFencesLateSuccessAndCannotReportArrival) {
  auto plan = first();
  RppController ctl(params());
  ctl.onPlan(0, "plan_status", plan.status);
  ctl.onPlan(0, "path", plan.path);
  healthyPose(ctl, 0, 1);
  ctl.setGoal(.01, "go", 4, 1, {});
  ASSERT_GT(ctl.update(.02, {1, 1, 0}, 0).v, 0);
  auto zones = Json::parse(
      R"({"schema":"astar.constraints/v1","header":{"frame_id":"map","stamp_ns":1,"header_seq":1},"revision":1,"keepout":[{"xmin":2,"xmax":3,"ymin":0,"ymax":4}],"cost_zones":[]})");
  auto blocked = send("constraints", zones).value();
  ASSERT_EQ(blocked.status["reason"], "no_path");
  ctl.onPlan(.03, "plan_status", blocked.status);
  ctl.onPlan(.04, "path", plan.path);
  ctl.onPlan(.04, "plan_status", plan.status);
  EXPECT_EQ(ctl.update(.05, {1, 1, 0}, 0).v, 0);
  EXPECT_TRUE(ctl.update(.06, {4, 1, 0}, 0).events.empty());
  EXPECT_TRUE(ctl.active());
  zones["revision"] = 2;
  zones["keepout"] = Json::array();
  auto open = send("constraints", zones).value();
  ctl.onPlan(.1, "plan_status", open.status);
  ctl.onPlan(.12, "path", open.path);
  EXPECT_GT(ctl.update(.13, {1, 1, 0}, 0).v, 0);
  ctl.cancel(.14, "cancel", "go");
  ctl.onPlan(.15, "path", open.path);
  ctl.onPlan(.15, "plan_status", open.status);
  EXPECT_EQ(ctl.update(.16, {1, 1, 0}, 0).v, 0);
}

TEST_F(Pipeline, ConflictsAndIncompletePlansFailClosed) {
  auto plan = first();
  for (auto key : {"revision", "goal_id", "execution", "plan_id", "schema"}) {
    auto bad = plan.path;
    bad[key] = key == std::string("revision") ? Json(2) : Json("wrong");
    RppController ctl(params());
    ctl.setGoal(0, "go", 4, 1, {});
    healthyPose(ctl, 0, 1);
    ctl.onPlan(0, "plan_status", plan.status);
    ctl.onPlan(0, "path", Json::parse(bad.dump()));
    EXPECT_EQ(ctl.update(.1, {1, 1, 0}, 0).v, 0) << key;
  }
}

TEST_F(Pipeline, TimedSim2DClosesLoopAndStopsOnTimingFailure) {
  auto plan = first();
  auto sm = smoothing::process(smoothing, plan.path.dump());
  ASSERT_TRUE(sm.path);
  auto timed = timing::process(timing, sm.path->dump());
  auto trajectory = Json::parse(timed.trajectory);
  auto ts = Json::parse(timed.status);
  auto p = params(true);
  sim2d_dora::SimConfig sim;
  sim.footprint = p.footprint;
  sim.start = {1, 1, 0};
  auto grid = map();
  sim2d_dora::Sim2D robot(sim, grid);
  RppController ctl(p);
  ctl.setGoal(0, "go", 4, 1, {});
  healthyPose(ctl, 0, 1);
  ctl.onPlan(0, "trajectory", trajectory);
  ctl.onPlan(0, "smooth_status", sm.status);
  ctl.onPlan(0, "plan_status", plan.status);
  EXPECT_EQ(ctl.update(0, robot.pose(), 0).v, 0);
  ctl.onPlan(0, "timing_status", ts);
  bool arrived = false;
  for (unsigned i = 1; i <= 600 && !arrived; i++) {
    double t = i * .05;
    robot.step(t);
    healthyPose(ctl, t, i + 1);
    ctl.onScan(t, robot.scan(t));
    auto out = ctl.update(t, robot.pose(), robot.v(), t);
    ASSERT_LE(out.v, .35);
    robot.setCmd(t, out.v, out.w);
    for (auto& event : out.events) arrived |= event.state == "SUCCEEDED";
  }
  EXPECT_TRUE(arrived);
  EXPECT_NEAR(robot.pose().x, 4, .05);
  EXPECT_EQ(robot.collisions(), 0);

  RppController stopped(p);
  stopped.setGoal(0, "go", 4, 1, {});
  healthyPose(stopped, 0, 1);
  stopped.onPlan(0, "trajectory", trajectory);
  stopped.onPlan(0, "smooth_status", sm.status);
  stopped.onPlan(0, "plan_status", plan.status);
  stopped.onPlan(0, "timing_status", ts);
  ASSERT_GT(stopped.update(.01, {1, 1, 0}, 0).v, 0);
  ts["success"] = false;
  stopped.onPlan(.02, "timing_status", ts);
  EXPECT_EQ(stopped.update(.03, {1, 1, 0}, 0).v, 0);
}
TEST_F(Pipeline, ExplicitTimedConfigEnablesStatusGate) {
  ControllerParams p;
  std::string err;
  ASSERT_TRUE(pure_pursuit::loadControllerParams(PIPELINE_DIR "/controller.json", p, err)) << err;
  EXPECT_EQ(p.plan_input, "timed_v2");
  EXPECT_TRUE(p.require_loc_status);
}

TEST_F(Pipeline, DelayedPreLossPlanCannotRestartAndTimeoutIsLatched) {
  auto plan = first();
  RppController ctl(params());
  ctl.setGoal(0, "go", 4, 1, {});
  ctl.onPlan(.1, "loc_status", localization(2, false));
  healthyPose(ctl, .2, 3);
  ctl.onPlan(.21, "path", plan.path);
  ctl.onPlan(.22, "plan_status", plan.status);
  EXPECT_EQ(ctl.update(.23, {1, 1, 0}, 0).v, 0);
  send("loc_status", localization(2, false));
  auto recovered = locate(3).value();
  ctl.onPlan(.3, "path", recovered.path);
  ctl.onPlan(.31, "plan_status", recovered.status);
  EXPECT_GT(ctl.update(.32, {1, 1, 0}, 0).v, 0);
  // A gap in localization must be noticed even if the next heartbeat
  // arrives before a delayed control tick.
  healthyPose(ctl, .9, 4);
  EXPECT_EQ(ctl.update(.91, {1, 1, 0}, 0).v, 0);
}
TEST_F(Pipeline, SmootherReadsTrinaryGridFromMapTools) {
  auto cfg = smoothing::loadSettings(PIPELINE_DIR "/smoother.json");
  EXPECT_DOUBLE_EQ(cfg.map.resolution, 0.05);
}

TEST_F(Pipeline, CanceledIncompleteAttemptNeverReactivates) {
  auto plan = first();
  RppController ctl(params());
  ctl.setGoal(0, "go", 4, 1, {});
  healthyPose(ctl, 0, 1);
  ctl.onPlan(0, "plan_status", plan.status);
  ctl.cancel(.1, "cancel", "go");
  ASSERT_TRUE(ctl.setGoal(.2, "go", 4, 1, {}));
  ctl.onPlan(.25, "path", plan.path);
  EXPECT_EQ(ctl.update(.3, {1, 1, 0}, 0).v, 0);
}

TEST_F(Pipeline, LegacyAndExecutionMetadataStayIntact) {
  auto legacy = config();
  legacy.v2 = legacy.require_loc_status = false;
  GlobalPlanner old(legacy, map());
  PlannerCore v1(old, 0);
  v1.onPose(0, {1, 1, 0});
  v1.onGoal(0, "v1", 4, 1);
  auto sm = smoothing::process(smoothing, v1.tick(0).value());
  ASSERT_TRUE(sm.path);
  ASSERT_EQ(sm.status["success"], true);
  EXPECT_FALSE(sm.path->contains("interface_version"));
  EXPECT_FALSE(sm.status.contains("plan_id"));
  auto malformed = *sm.path;
  malformed["revision"] = 1;
  EXPECT_FALSE(smoothing::process(smoothing, malformed.dump()).path);
  EXPECT_TRUE(timing::process(timing, malformed.dump()).trajectory.empty());

  auto e = Json::parse(
      R"({"robot_id":"r","resource":"base","task_id":"t","backend_goal_id":"go","backend_instance":"i","boot_id":"b","control_epoch":"1","hard_deadline_ns":"2","limits":{"linear_speed_m_s":0.15,"angular_speed_rad_s":0.3}})");
  goal["execution"] = e;
  auto plan = first();
  auto v2 = smoothing::process(smoothing, plan.path.dump());
  ASSERT_TRUE(v2.path);
  auto timed = timing::process(timing, v2.path->dump());
  auto traj = Json::parse(timed.trajectory);
  EXPECT_EQ(v2.status.at("execution"), e);
  EXPECT_EQ(Json::parse(timed.status).at("execution"), e);
  EXPECT_EQ(traj.at("execution"), e);
  EXPECT_EQ(traj.at("limits").at("v_max_mps"), .15);
  RppController ctl(params());
  ctl.setGoal(0, "go", 4, 1, {}, e);
  healthyPose(ctl, 0, 1);
  ctl.onPlan(0, "path", *v2.path);
  plan.status.erase("execution");
  ctl.onPlan(0, "plan_status", plan.status);
  EXPECT_EQ(ctl.update(.1, {1, 1, 0}, 0).v, 0);
}

TEST_F(Pipeline, OnlyMatchingHeadersAndFreshAttemptsAuthorizeMotion) {
  auto plan = first();
  auto cfg = params();
  cfg.path_timeout_s = .2;
  for (auto test : {"header", "timeout", "pose", "generation"}) {
    SCOPED_TRACE(test);
    RppController ctl(cfg);
    ctl.setGoal(0, "go", 4, 1, {});
    healthyPose(ctl, 0, 1);
    ctl.onPlan(0, "plan_status", plan.status);
    auto path = plan.path;
    if (std::string(test) == "header") path["header"]["timestamp"] = 100.;
    ctl.onPlan(.01, "path", path);
    if (std::string(test) != "header") ASSERT_GT(ctl.update(.02, {1, 1, 0}, 0).v, 0);
    if (std::string(test) == "pose") ctl.update(.03, {1, 1, 0}, 0, -1.);
    if (std::string(test) == "generation") {
      auto next = localization(0);
      next["generation"] = 2u;
      ctl.onPlan(.03, "loc_status", next);
    }
    ctl.onPlan(.1, "plan_status", plan.status);
    ctl.onPlan(.12, "path", path);
    EXPECT_EQ(ctl.update(std::string(test) == "timeout" ? .21 : .15, {1, 1, 0}, 0).v, 0);
  }
}

TEST_F(Pipeline, APostLossPlanMustWaitForTheControllersOwnPose) {
  auto plan = first();
  RppController ctl(params());
  ctl.setGoal(0, "go", 4, 1, {});
  ctl.onPlan(0, "loc_status", localization(1));
  ctl.onPlan(.01, "plan_status", plan.status);
  ctl.onPlan(.02, "path", plan.path);
  EXPECT_EQ(ctl.update(.03, {1, 1, 0}, 0, 0).v, 0);
  ASSERT_TRUE(ctl.acceptPose({{"generation", 1u}, {"header_seq", 1u}}));
  EXPECT_GT(ctl.update(.035, {1, 1, 0}, 0, .034).v, 0);
  ctl.onPlan(.04, "loc_status", localization(2, false));
  send("loc_status", localization(2, false));
  auto fresh = locate(3).value();
  ctl.onPlan(.05, "loc_status", localization(3));
  ctl.onPlan(.06, "plan_status", fresh.status);
  ctl.onPlan(.07, "path", fresh.path);
  EXPECT_EQ(ctl.update(.08, {1, 1, 0}, 0, 0).v, 0);
  EXPECT_FALSE(ctl.acceptPose({{"generation", 1u}, {"header_seq", 1u}}));
  ASSERT_TRUE(ctl.acceptPose({{"generation", 1u}, {"header_seq", 3u}}));
  EXPECT_GT(ctl.update(.09, {1, 1, 0}, 0, .085).v, 0);
  ASSERT_TRUE(ctl.acceptPose({{"generation", 1u}, {"header_seq", 4u}}));
  EXPECT_EQ(ctl.update(.1, {1, 1, 0}, 0, .095).v, 0);
  ctl.onPlan(.11, "loc_status", localization(4));
  EXPECT_GT(ctl.update(.12, {1, 1, 0}, 0, .095).v, 0);
}

TEST_F(Pipeline, DelayedFirstPlanAfterHealthGapNeedsANewerSource) {
  auto plan = first();
  for (bool timeout : {true, false}) {
    RppController ctl(params());
    ctl.setGoal(0, "go", 4, 1, {});
    healthyPose(ctl, 0, 1);
    if (!timeout) ctl.onPlan(.01, "loc_status", Json());
    double t = timeout ? .6 : .1;
    healthyPose(ctl, t, 2);
    ctl.onPlan(t, "plan_status", plan.status);
    ctl.onPlan(t, "path", plan.path);
    EXPECT_EQ(ctl.update(t + .01, {1, 1, 0}, 0).v, 0);
  }
}

TEST_F(Pipeline, ZeroIsAValidFirstLocalizationSequenceAndGeneration) {
  auto plan = first();
  plan.status["localization"] = {{"generation", 0u}, {"header_seq", 0u}};
  auto loc = localization(0);
  loc["generation"] = 0u;
  RppController ctl(params());
  ctl.setGoal(0, "go", 4, 1, {});
  ctl.onPlan(0, "loc_status", loc);
  ASSERT_TRUE(ctl.acceptPose({{"generation", 0u}, {"header_seq", 0u}}));
  ctl.onPlan(0, "plan_status", plan.status);
  ctl.onPlan(0, "path", plan.path);
  EXPECT_GT(ctl.update(.1, {1, 1, 0}, 0).v, 0);
}
}  // namespace
