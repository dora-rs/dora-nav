#include "hybrid_core.h"

#include <algorithm>

#include <chrono>
#include <cmath>
#include <cstdio>

#include <nlohmann/json.hpp>

namespace hybrid_astar {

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

std::string describePlan(const nlohmann::json& m, double plan_ms, int iterations) {
  char tail[96];
  std::snprintf(tail, sizeof tail, "%.1f ms, %d iterations", plan_ms, iterations);
  const std::string head = "plan for " + m.value("goal_id", std::string("?")) +
                           (m.contains("replan_seq") ? " (replan " + m["replan_seq"].dump() + ")" : std::string()) + ": ";
  if (m.value("error", false)) return head + m.value("reason", std::string("error")) + ", " + tail;
  const auto& poses = m.at("poses");
  int cusps = 0;
  for (size_t i = 1; i < poses.size(); ++i) cusps += poses[i]["dir"] != poses[i - 1]["dir"];
  return head + "ok, " + std::to_string(poses.size()) + " poses, " + std::to_string(cusps) + " cusps, " +
         (m.value("start_escape", false) ? "start escape, " : "") +
         (m.value("final_approach", false) ? "final approach, " : "") + tail;
}

nlohmann::json planInfo(const nlohmann::json& m) {
  const auto& poses = m.at("poses");
  int cusps = 0;
  double len = 0;
  for (size_t i = 1; i < poses.size(); ++i) {
    cusps += poses[i]["dir"] != poses[i - 1]["dir"];
    len += std::hypot(poses[i]["x"].get<double>() - poses[i - 1]["x"].get<double>(),
                      poses[i]["y"].get<double>() - poses[i - 1]["y"].get<double>());
  }
  nlohmann::json j = {{"goal_id", m.value("goal_id", std::string())}, {"ok", !m.value("error", false)},
                      {"poses", poses.size()}, {"cusps", cusps}, {"length_m", std::round(len * 1000.0) / 1000.0}};
  if (m.contains("reason")) j["reason"] = m["reason"];
  if (m.contains("replan_seq")) j["replan_seq"] = m["replan_seq"];
  if (m.value("start_escape", false)) j["start_escape"] = true;
  if (m.value("final_approach", false)) j["final_approach"] = true;
  return j;
}

HybridCore::HybridCore(HybridPlanner& p, double period, double resend) : planner_(p), period_(period), resend_(resend) {}

bool HybridCore::onGoal(double, const std::string& id, double x, double y, std::optional<double> yaw, const nlohmann::json& execution) {
  if (!execution_goals_.admit(id,x,y,yaw,execution)) return false;
  execution_=execution;
  goal_id_ = id; gx_ = x; gy_ = y; gyaw_ = yaw; active_ = true; planned_ = false; replan_seq_.reset();
  return true;
}

bool HybridCore::onReplan(double, const std::string& goal_id, int seq, const nlohmann::json& execution) {
  if (!active_ || !planned_ || goal_id != goal_id_ || execution != execution_ || seq < 0) return false;
  replan_seq_ = seq;
  return true;
}

bool HybridCore::onCancel(double, const std::string& goal_id, const nlohmann::json& execution) {
  if (!execution.empty()) execution_goals_.retire(goal_id,execution);
  if (!execution_.empty()) { if (!dora_nav::execution::scoped_cancel(goal_id_,execution_,goal_id,execution)) return false; }
  else if (!execution.empty()) return false;
  if (!goal_id.empty() && !sameGoal(goal_id_, goal_id)) return false;  // an earlier goal's cancel
  active_ = false;
  return true;
}

void HybridCore::onGoalEnded(double, const std::string& id, const nlohmann::json& execution) {
  if (execution==execution_ && id==goal_id_) active_=false;
}

void HybridCore::onPose(double, const nav_costmap::Pose2D& pose) { pose_ = pose; }

std::optional<std::string> HybridCore::tick(double t) {
  planned_now_ = false;
  if (!active_ || !pose_) return std::nullopt;
  const std::optional<int> answer = replan_seq_;
  replan_seq_.reset();
  if (!answer && planned_ && period_ <= 0 && resend_ > 0 && last_ok_ && t - last_send_t_ >= resend_ - 1e-9) {
    last_send_t_ = t;
    nlohmann::json j = {{"header", {{"timestamp", t}, {"seq", ++seq_}, {"frame_id", "map"}}}, {"goal_id", goal_id_},
                        {"poses", last_poses_}, {"error", false}};
    if (!execution_.empty()) j["execution"]=execution_;
    return j.dump();
  }
  if (!answer && planned_ && (period_ <= 0 || t - last_plan_t_ < period_ - 1e-9)) return std::nullopt;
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
  planned_ = true; last_plan_t_ = t; last_send_t_ = t;
  nlohmann::json j = {{"header", {{"timestamp", t}, {"seq", ++seq_}, {"frame_id", "map"}}}, {"goal_id", goal_id_},
                      {"poses", nlohmann::json::array()}, {"error", !r.ok}};
  for (const auto& p : r.poses) j["poses"].push_back({{"x", p.x}, {"y", p.y}, {"yaw", p.yaw}, {"dir", p.dir}});
  if (!r.ok) j["reason"] = r.reason;
  if (r.start_escape) j["start_escape"] = true;  // planned out of the planning margin (hybrid_planner.h)
  if (r.final_approach) j["final_approach"] = true;  // ends with the final approach (hybrid_planner.h)
  if (answer) j["replan_seq"] = *answer;
  if (!answer || r.ok) { last_ok_ = r.ok; last_poses_ = j["poses"]; }  // a failed replan keeps the last good plan
  if (!execution_.empty()) j["execution"]=execution_;
    return j.dump();
}

}  // namespace hybrid_astar
