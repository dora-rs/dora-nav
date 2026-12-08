#include "resume_node_core.h"

namespace goal_resume_dora {

ResumeNodeCore::ResumeNodeCore(ResumeParams p, double trust_stale_s) : logic_(p), trust_stale_s_(trust_stale_s) {}

Goal ResumeNodeCore::on_goal_msg(double t, Goal g) {
  ++seq_;
  if (g.id.empty()) g.id = "g" + std::to_string(seq_);
  if (g.source.empty()) g.source = "user";
  tracked_.clear();
  if (g.source == "user") {
    logic_.on_goal(t, g);
    tracked_.insert(g.id);
  } else {
    logic_.on_foreign_goal(t);
  }
  return g;
}

void ResumeNodeCore::on_goal_status(double t, const std::string& id, const std::string& state) {
  if (!tracked_.count(id) || reported_.count(id)) return;
  std::optional<Outcome> o;
  if (state == "SUCCEEDED") o = Outcome::SUCCEEDED;
  else if (state == "CANCELED") o = Outcome::CANCELED;
  else if (state == "ABORTED") o = Outcome::ABORTED;
  if (!o) return;
  reported_.insert(id);
  logic_.on_goal_ended(t, *o);
}

void ResumeNodeCore::on_trust(double t, int status) {
  trust_t_ = t;
  logic_.on_trust(t, status == 0);
}

void ResumeNodeCore::on_refine_state(double t, const std::string& first_word) { logic_.on_refine_state(t, first_word); }

void ResumeNodeCore::on_gate_cancel(double t, const std::string& reason, const std::string& goal_id) {
  if (!reason.empty() && reason != "loc_lost") logic_.on_operator_cancel(t, reason, goal_id);
}

std::optional<Goal> ResumeNodeCore::tick(double t) {
  // A silent loc_trust is a loss that began at its last status (not at the tick that noticed): the gate's cancel comes
  // stale_status_s + cancel_after_s after that last status, which must count as >= min_loss_s of loss (final review).
  if (!trust_t_ || t - *trust_t_ > trust_stale_s_) logic_.on_trust(trust_t_ ? *trust_t_ : t, false);
  auto g = logic_.should_resend(t);
  if (!g) return std::nullopt;
  Goal r = *g;
  r.id = g->id + "-r" + std::to_string(logic_.resumes());
  r.source = "resume";
  tracked_.clear(); tracked_.insert(r.id);
  return r;
}

}  // namespace goal_resume_dora
