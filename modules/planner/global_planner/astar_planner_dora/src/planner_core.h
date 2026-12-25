// PlannerCore -- when the planner node plans. Plans as soon as it has a goal and a pose (a goal that arrives
// before any pose is planned on the first pose), then every replan_period_s (0 = once per goal) until the goal is
// cancelled or ends (goal_status of that id). A failed plan clears the scan obstacle layer and tries once more
// (Nav2's "clear the global costmap, replan" recovery) before an error path is sent.
//   path JSON:
//   {"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y"}..],"error":bool,"reason"?}
#pragma once

#include <optional>
#include <string>

#include "dora_nav/execution_contract.hpp"
#include "global_planner.h"
#include "pose_guard.h"

namespace astar_planner {

class PlannerCore {
 public:
  PlannerCore(GlobalPlanner& planner, double replan_period_s);
  bool onGoal(double t, const std::string& id, double x, double y, const nlohmann::json& execution = {});
  // goal_id "" (the gate's own cancels): stop; else only if planning goal_id or a resend of it. True if stopped.
  bool onCancel(double t, const std::string& goal_id = "", const nlohmann::json& execution = {});
  void onGoalEnded(double t, const std::string& id, const nlohmann::json& execution = {});
  void onPose(double t, const nav_costmap::Pose2D& pose);
  void onSample(PoseSample sample) { pose_ = std::move(sample); }
  const nav_costmap::Pose2D* currentPose();
  bool confirmPlan();
  void invalidatePose() { pose_.reset(); }
  bool active() const { return active_; }
  const std::string& goalId() const { return goal_id_; }
  const nlohmann::json& execution() const { return execution_; }
  Point goal() const { return {gx_, gy_}; }
  std::optional<std::string> tick(double t);

 private:
  dora_nav::execution::GoalGuard execution_goals_;
  nlohmann::json execution_;
  GlobalPlanner& planner_;
  double period_;
  std::optional<PoseSample> pose_;
  std::string goal_id_;
  double gx_ = 0, gy_ = 0;
  bool active_ = false, planned_ = false;
  double last_plan_t_ = 0;
  unsigned long seq_ = 0;
};

}  // namespace astar_planner
