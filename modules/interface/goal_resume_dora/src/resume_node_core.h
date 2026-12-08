// ResumeNodeCore -- the Dora goal_resume node's logic around ResumeLogic. Every goal enters the navigation stack here
// and is forwarded (on_goal_msg returns it with id / source filled in: legacy {"x","y","yaw"} goals get "g<n>" and
// "user"). Goals from source "user" are tracked and resumable; any other source is a foreign goal (same rule as the
// ROS node: ORS retries its own goals). Only the tracked goal's (or its resend's) terminal goal_status counts. A
// loc_trust status older than trust_stale_s counts as lost, from the time of the last status received. A resend gets id "<id>-r<n>" and source "resume".
#pragma once

#include <set>
#include <string>

#include "resume_logic.h"

namespace goal_resume_dora {

class ResumeNodeCore {
 public:
  explicit ResumeNodeCore(ResumeParams p, double trust_stale_s = 1.0);
  Goal on_goal_msg(double t, Goal g);
  void on_goal_status(double t, const std::string& id, const std::string& state);
  void on_trust(double t, int status);
  void on_refine_state(double t, const std::string& first_word);
  void on_gate_cancel(double t, const std::string& reason, const std::string& goal_id = "");  // "" / "loc_lost": nothing; else forget the goal (M5b)
  std::optional<Goal> tick(double t);
  const ResumeLogic& logic() const { return logic_; }

 private:
  ResumeLogic logic_;
  double trust_stale_s_;
  std::optional<double> trust_t_;
  std::set<std::string> tracked_, reported_;
  unsigned long seq_ = 0;
};

}  // namespace goal_resume_dora
