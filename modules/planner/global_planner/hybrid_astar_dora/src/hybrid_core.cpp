#include "hybrid_core.h"

#include <chrono>
#include <cmath>
#include <cstdio>

#include <nlohmann/json.hpp>

namespace hybrid_astar {

std::string describePlan(const nlohmann::json& m, double plan_ms, int iterations) {
  char tail[96];
  std::snprintf(tail, sizeof tail, "%.1f ms, %d iterations", plan_ms, iterations);
  const std::string head = "plan for " + m.value("goal_id", std::string("?")) + ": ";
  if (m.value("error", false)) return head + m.value("reason", std::string("error")) + ", " + tail;
  const auto& poses = m.at("poses");
  int cusps = 0;
  for (size_t i = 1; i < poses.size(); ++i) cusps += poses[i]["dir"] != poses[i - 1]["dir"];
  return head + "ok, " + std::to_string(poses.size()) + " poses, " + std::to_string(cusps) + " cusps, " + tail;
}

HybridCore::HybridCore(HybridPlanner& p, double period, double resend) : planner_(p), period_(period), resend_(resend) {}

void HybridCore::onGoal(double, const std::string& id, double x, double y, std::optional<double> yaw) {
  goal_id_ = id; gx_ = x; gy_ = y; gyaw_ = yaw; active_ = true; planned_ = false;
}

void HybridCore::onCancel(double) { active_ = false; }

void HybridCore::onGoalEnded(double, const std::string& id) { if (id == goal_id_) active_ = false; }

void HybridCore::onPose(double, const nav_costmap::Pose2D& pose) { pose_ = pose; }

std::optional<std::string> HybridCore::tick(double t) {
  planned_now_ = false;
  if (!active_ || !pose_) return std::nullopt;
  if (planned_ && period_ <= 0 && resend_ > 0 && last_ok_ && t - last_send_t_ >= resend_ - 1e-9) {
    last_send_t_ = t;
    nlohmann::json j = {{"header", {{"timestamp", t}, {"seq", ++seq_}, {"frame_id", "map"}}}, {"goal_id", goal_id_},
                        {"poses", last_poses_}, {"error", false}};
    return j.dump();
  }
  if (planned_ && (period_ <= 0 || t - last_plan_t_ < period_ - 1e-9)) return std::nullopt;
  if (!gyaw_) {  // no yaw: face away from where the robot is; within goal_tolerance_xy keep its heading (the
                // direction of a few centimetres is noise)
    const double dx = gx_ - pose_->x, dy = gy_ - pose_->y;
    gyaw_ = std::hypot(dx, dy) <= planner_.config().goal_tolerance_xy ? pose_->yaw : std::atan2(dy, dx);
  }
  const nav_costmap::Pose2D goal{gx_, gy_, *gyaw_};
  const auto t0 = std::chrono::steady_clock::now();
  HybridResult r = planner_.plan(*pose_, goal);
  if (!r.ok && (r.reason == "no_path" || r.reason == "goal_blocked" || r.reason == "start_in_lethal")) {
    planner_.clearObstacles();  // Nav2's recovery: clear the costmap's obstacle marks, replan once
    r = planner_.plan(*pose_, goal);
  }
  planned_now_ = true;
  plan_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  iterations_ = r.iterations;
  planned_ = true; last_plan_t_ = t; last_send_t_ = t; last_ok_ = r.ok;
  nlohmann::json j = {{"header", {{"timestamp", t}, {"seq", ++seq_}, {"frame_id", "map"}}}, {"goal_id", goal_id_},
                      {"poses", nlohmann::json::array()}, {"error", !r.ok}};
  for (const auto& p : r.poses) j["poses"].push_back({{"x", p.x}, {"y", p.y}, {"yaw", p.yaw}, {"dir", p.dir}});
  if (!r.ok) j["reason"] = r.reason;
  last_poses_ = j["poses"];
  return j.dump();
}

}  // namespace hybrid_astar
