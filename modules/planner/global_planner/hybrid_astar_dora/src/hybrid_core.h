// HybridCore -- when the Hybrid-A* node plans (astar's PlannerCore, with a goal heading). Plans as soon as it has a
// goal and a pose (a goal that arrives before any pose is planned on the first pose), then every replan_period_s
// (0 = once per goal) until the goal is cancelled or ends (goal_status of that id). A failed plan (no_path,
// goal_blocked, start_in_lethal) clears the scan obstacle layer and tries once more (Nav2's "clear the global
// costmap, replan" recovery) before an error path is sent. A goal without a yaw faces from the pose of its first plan
// to the goal; replans keep that heading.
//   path JSON: {"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y","yaw","dir"}..],"error":bool,
//               "reason"?}
#pragma once

#include <optional>
#include <string>

#include "hybrid_planner.h"

namespace hybrid_astar {

class HybridCore {
 public:
  HybridCore(HybridPlanner& planner, double replan_period_s);
  void onGoal(double t, const std::string& id, double x, double y, std::optional<double> yaw);
  void onCancel(double t);
  void onGoalEnded(double t, const std::string& id);
  void onPose(double t, const nav_costmap::Pose2D& pose);
  std::optional<std::string> tick(double t);

 private:
  HybridPlanner& planner_;
  double period_;
  std::optional<nav_costmap::Pose2D> pose_;
  std::string goal_id_;
  double gx_ = 0, gy_ = 0;
  std::optional<double> gyaw_;
  bool active_ = false, planned_ = false;
  double last_plan_t_ = 0;
  unsigned long seq_ = 0;
};

}  // namespace hybrid_astar
