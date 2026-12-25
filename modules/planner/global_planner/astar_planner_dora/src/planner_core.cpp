#include "planner_core.h"

#include <algorithm>

#include <nlohmann/json.hpp>

namespace astar_planner {

namespace {
// id is goal_id itself or a goal_resume resend of it (<goal_id>-r<n>); as nav_command.same_goal.
bool sameGoal(const std::string& id, const std::string& goal_id) {
  if (id.empty() || goal_id.empty()) return false;
  if (id == goal_id) return true;
  const size_t n = goal_id.size();
  if (id.size() <= n + 2 || id.compare(0, n, goal_id) != 0 || id.compare(n, 2, "-r") != 0) return false;
  return std::all_of(id.begin() + static_cast<long>(n) + 2, id.end(), [](char ch) { return ch >= '0' && ch <= '9'; });
}
}  // namespace

PlannerCore::PlannerCore(GlobalPlanner& p, double period) : planner_(p), period_(period) {}

bool PlannerCore::onGoal(double, const std::string& id, double x, double y, const nlohmann::json& execution) {
  if (!execution_goals_.admit(id,x,y,std::nullopt,execution)) return false;
  execution_=execution;
  goal_id_ = id; gx_ = x; gy_ = y; active_ = true; planned_ = false;
  return true;
}

bool PlannerCore::onCancel(double, const std::string& goal_id, const nlohmann::json& execution) {
  if (!execution.empty()) execution_goals_.retire(goal_id,execution);
  if (!execution_.empty()) { if (!dora_nav::execution::scoped_cancel(goal_id_,execution_,goal_id,execution)) return false; }
  else if (!execution.empty()) return false;
  if (!goal_id.empty() && !sameGoal(goal_id_, goal_id)) return false;  // an earlier goal's cancel
  active_ = false;
  return true;
}

void PlannerCore::onGoalEnded(double, const std::string& id, const nlohmann::json& execution) {
  if (execution==execution_ && id==goal_id_) active_=false;
}

void PlannerCore::onPose(double, const nav_costmap::Pose2D& pose) {
  pose_.emplace().pose = pose;
}

const nav_costmap::Pose2D* PlannerCore::currentPose() {
  if (pose_ && !pose_->fresh()) invalidatePose();
  return pose_ ? &pose_->pose : nullptr;
}

// An expired attempt must not consume a one-shot goal or start a new period.
bool PlannerCore::confirmPlan() {
  if (currentPose()) return true;
  planned_ = false;
  return false;
}

std::optional<std::string> PlannerCore::tick(double t) {
  if (!active_ || !currentPose()) return std::nullopt;
  if (planned_ && (period_ <= 0 || t - last_plan_t_ < period_ - 1e-9)) return std::nullopt;
  PlanResult r = planner_.plan(pose_->pose, gx_, gy_);
  if (!r.ok && (r.reason == "no_path" || r.reason == "goal_blocked" || r.reason == "start_in_lethal")) {
    if (!confirmPlan()) return std::nullopt;
    planner_.clearObstacles();  // Nav2's recovery: clear the costmap's obstacle marks, replan once
    if (!confirmPlan()) return std::nullopt;
    r = planner_.plan(pose_->pose, gx_, gy_);
  }
  planned_ = true; last_plan_t_ = t;
  nlohmann::json j = {{"header", {{"timestamp", t}, {"seq", ++seq_}, {"frame_id", "map"}}}, {"goal_id", goal_id_},
                      {"poses", nlohmann::json::array()}, {"error", !r.ok}};
  for (const auto& p : r.poses) j["poses"].push_back({{"x", p[0]}, {"y", p[1]}});
  if (!r.ok) j["reason"] = r.reason;
  if (!execution_.empty()) j["execution"]=execution_;
  return j.dump();
}

}  // namespace astar_planner
