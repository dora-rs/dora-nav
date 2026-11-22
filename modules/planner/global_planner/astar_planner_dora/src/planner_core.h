// PlannerCore -- when the planner node plans. Plans as soon as it has a goal and a pose (a goal that arrives before
// any pose is planned on the first pose), then every replan_period_s (0 = once per goal) until the goal is cancelled or
// ends (goal_status of that id). A failed plan clears the scan obstacle layer and tries once more (Nav2's "clear the
// global costmap, replan" recovery) before an error path is sent.
//   path JSON: {"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y"}..],"error":bool,"reason"?}
#pragma once

#include <optional>
#include <string>

#include "global_planner.h"

namespace astar_planner {

class PlannerCore {
 public:
  PlannerCore(GlobalPlanner& planner, double replan_period_s);
  void onGoal(double t, const std::string& id, double x, double y);
  void onCancel(double t);
  void onGoalEnded(double t, const std::string& id);
  void onPose(double t, const nav_costmap::Pose2D& pose);
  std::optional<std::string> tick(double t);

 private:
  GlobalPlanner& planner_;
  double period_;
  std::optional<nav_costmap::Pose2D> pose_;
  std::string goal_id_;
  double gx_ = 0, gy_ = 0;
  bool active_ = false, planned_ = false;
  double last_plan_t_ = 0;
  unsigned long seq_ = 0;
};

}  // namespace astar_planner
