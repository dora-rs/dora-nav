// ResumeLogic -- superlio_nav/goal_resume.py (superlio_stack, Apache-2.0) ported line by line: after a localization
// loss threw a navigation goal away, send it again once the robot is relocalized. The gate cancels every goal after
// 2 s of lost localization; this remembers the user's goal. If it ends CANCELED / ABORTED while loc_trust is not ok
// (for at least min_loss_s), it is pending; it is re-sent when loc_trust has been ok for settle_s and loc_refine is
// TRACKING, and loc_refine went through RELOCALIZING / CONVERGING since the loss -- at most max_resumes times per goal.
// Forgotten: SUCCEEDED, ended while localized (the user's cancel, or no path), replaced by a new or a foreign goal,
// pending longer than pending_timeout_s. Times are seconds on one clock.
#pragma once

#include <optional>
#include <string>
#include <nlohmann/json.hpp>

namespace goal_resume_dora {

struct Goal { std::string id, source; double x = 0, y = 0, yaw = 0; bool has_yaw = true; std::string frame; nlohmann::json execution; };
enum class Outcome { SUCCEEDED, CANCELED, ABORTED };

struct ResumeParams { int max_resumes = 2; double settle_s = 1.0, min_loss_s = 1.5, pending_timeout_s = 120.0; };

class ResumeLogic {
 public:
  explicit ResumeLogic(ResumeParams p = {});
  void on_goal(double t, const Goal& g);
  void on_foreign_goal(double t);
  void on_trust(double t, bool ok);
  void on_refine_state(double t, const std::string& state);
  void on_goal_ended(double t, Outcome outcome);
  // Plan 7 M5b: disarm / estop / chassis / user -> forget; a user cancel naming another goal (goal_id) keeps it
  void on_operator_cancel(double t, const std::string& reason, const std::string& goal_id = "");
  std::optional<Goal> should_resend(double t);
  int resumes() const { return resumes_; }
  const ResumeParams& params() const { return p_; }
  const std::string& last_decision() const { return last_decision_; }

 private:
  void forget(const std::string& why);
  ResumeParams p_;
  std::optional<double> lost_since_, last_reloc_t_, ok_since_;
  std::optional<std::pair<double, double>> pending_t_;  // (ended time, loss start) of the pending goal
  std::optional<Goal> goal_;
  bool pending_ = false, trust_ok_ = false;
  int resumes_ = 0;
  std::string refine_, last_decision_;
};

}  // namespace goal_resume_dora
