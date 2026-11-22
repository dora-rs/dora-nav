#include "planner_core.h"

#include <nlohmann/json.hpp>

namespace astar_planner {

PlannerCore::PlannerCore(GlobalPlanner& p, double period) : planner_(p), period_(period) {}

void PlannerCore::onGoal(double, const std::string& id, double x, double y) {
  goal_id_ = id; gx_ = x; gy_ = y; active_ = true; planned_ = false;
}

void PlannerCore::onCancel(double) { active_ = false; }

void PlannerCore::onGoalEnded(double, const std::string& id) { if (id == goal_id_) active_ = false; }

void PlannerCore::onPose(double, const nav_costmap::Pose2D& pose) { pose_ = pose; }

std::optional<std::string> PlannerCore::tick(double t) {
  if (!active_ || !pose_) return std::nullopt;
  if (planned_ && (period_ <= 0 || t - last_plan_t_ < period_ - 1e-9)) return std::nullopt;
  PlanResult r = planner_.plan(*pose_, gx_, gy_);
  if (!r.ok && (r.reason == "no_path" || r.reason == "goal_blocked" || r.reason == "start_in_lethal")) {
    planner_.clearObstacles();  // Nav2's recovery: clear the costmap's obstacle marks, replan once
    r = planner_.plan(*pose_, gx_, gy_);
  }
  planned_ = true; last_plan_t_ = t;
  nlohmann::json j = {{"header", {{"timestamp", t}, {"seq", ++seq_}, {"frame_id", "map"}}}, {"goal_id", goal_id_},
                      {"poses", nlohmann::json::array()}, {"error", !r.ok}};
  for (const auto& p : r.poses) j["poses"].push_back({{"x", p[0]}, {"y", p[1]}});
  if (!r.ok) j["reason"] = r.reason;
  return j.dump();
}

}  // namespace astar_planner
