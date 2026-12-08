// HybridCore -- when the Hybrid-A* node plans (astar's PlannerCore, with a goal heading). Plans as soon as it has a
// goal and a pose (a goal that arrives before any pose is planned on the first pose), then every replan_period_s
// (0 = once per goal) until the goal is cancelled or ends (goal_status of that id). A failed plan (no_path,
// goal_blocked, start_in_lethal) clears the scan obstacle layer and tries once more (Nav2's "clear the global
// costmap, replan" recovery) before an error path is sent. A goal without a yaw faces from the pose of its first plan
// to the goal (within the planner's goal_tolerance_xy of that pose: the pose's heading); replans keep that heading.
// With replan_period_s 0 and resend_period_s > 0, the last successful plan of an active goal is re-sent every
// resend_period_s (same goal_id and poses, fresh timestamp, next seq): the controller treats an old path as a dead
// planner. An error path, a cancelled or ended goal is never re-sent.
// onReplan (the controller's replan request at a cusp or at the goal, rpp_controller.h): the next tick plans from the
// current pose whatever replan_period_s says, and the path carries "replan_seq": seq (the controller waits for it). A
// failed replan sends an error path with replan_seq (the controller drives on; it does not end the goal) and keeps the
// last good plan for the re-sends. Requests for another goal, or before the first plan, are ignored.
//   path JSON: {"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y","yaw","dir"}..],"error":bool,
//               "reason"?, "replan_seq"? (an answer to onReplan), "start_escape"?: true (planned out of the planning
//               margin, hybrid_planner.h; the log line says "start escape", plan_info carries it)}
#pragma once

#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "hybrid_planner.h"
#include "dora_nav/execution_contract.hpp"

namespace hybrid_astar {

// One log line (without the "[hybrid_astar] " prefix) for a plan's path JSON: "plan for <goal_id>: ok, <N> poses,
// <C> cusps, <T> ms, <I> iterations", or "plan for <goal_id>: <reason>, <T> ms, <I> iterations" for an error path.
// A cusp is a change of `dir` between two consecutive poses.
std::string describePlan(const nlohmann::json& path_msg, double plan_ms, int iterations);

// The plan_info message for a plan's path JSON (not for re-sends): {"goal_id","ok","poses","cusps","length_m",
// "reason"? (error), "replan_seq"?} -- small enough for nav_logger (live derives an Ackermann goal's time limit from
// the first plan's length and cusps). timestamp is added by the node.
nlohmann::json planInfo(const nlohmann::json& path_msg);

class HybridCore {
 public:
  HybridCore(HybridPlanner& planner, double replan_period_s, double resend_period_s = 0);
  bool onGoal(double t, const std::string& id, double x, double y, std::optional<double> yaw, const nlohmann::json& execution = {});
  // goal_id "" (the gate's own cancels): stop; else only if planning goal_id or a resend of it. True if stopped.
  bool onCancel(double t, const std::string& goal_id = "", const nlohmann::json& execution = {});
  void onGoalEnded(double t, const std::string& id, const nlohmann::json& execution = {});
  void onPose(double t, const nav_costmap::Pose2D& pose);
  bool onReplan(double t, const std::string& goal_id, int seq, const nlohmann::json& execution = {});
  std::optional<std::string> tick(double t);
  // The last tick that planned (not a re-send): its time around planner.plan() (steady_clock, both attempts of a
  // recovery) and the iterations of the plan sent. lastTickPlanned() is false when the last tick did not plan.
  bool lastTickPlanned() const { return planned_now_; }
  double lastPlanMs() const { return plan_ms_; }
  int lastIterations() const { return iterations_; }

 private:
  dora_nav::execution::GoalGuard execution_goals_;
  nlohmann::json execution_;
  HybridPlanner& planner_;
  double period_, resend_;
  std::optional<nav_costmap::Pose2D> pose_;
  std::string goal_id_;
  double gx_ = 0, gy_ = 0;
  std::optional<double> gyaw_;
  bool active_ = false, planned_ = false;
  double last_plan_t_ = 0, last_send_t_ = 0;
  bool last_ok_ = false;
  nlohmann::json last_poses_;  // the last plan's poses, re-sent as they are
  unsigned long seq_ = 0;
  bool planned_now_ = false;
  double plan_ms_ = 0;
  int iterations_ = 0;
  std::optional<int> replan_seq_;  // a replan request to answer
};

}  // namespace hybrid_astar
