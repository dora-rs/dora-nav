// ResumeLogic -- superlio_nav/goal_resume.py ported line by line (see resume_logic.h).
#include "resume_logic.h"

#include <algorithm>
#include <cstdio>

namespace goal_resume_dora {

namespace {
bool sameGoal(const std::string& id, const std::string& goal_id) {
  if (id.empty() || goal_id.empty()) return false;
  if (id == goal_id) return true;
  const size_t n = goal_id.size();
  if (id.size() <= n + 2 || id.compare(0, n, goal_id) != 0 || id.compare(n, 2, "-r") != 0) return false;
  return std::all_of(id.begin() + static_cast<long>(n) + 2, id.end(), [](char ch) { return ch >= '0' && ch <= '9'; });
}
// one of the two ids is the other or a resend of it
bool related(const std::string& a, const std::string& b) { return sameGoal(a, b) || sameGoal(b, a); }

const char* lower(Outcome o) { return o == Outcome::SUCCEEDED ? "succeeded" : o == Outcome::CANCELED ? "canceled" : "aborted"; }
}  // namespace

ResumeLogic::ResumeLogic(ResumeParams p) : p_(p) {}

void ResumeLogic::forget(const std::string& why) {
  goal_.reset(); pending_ = false;
  last_decision_ = "forget (" + why + ")";
}

void ResumeLogic::on_goal(double, const Goal& g) {
  goal_ = g; pending_ = false; resumes_ = 0;
  last_decision_ = "new goal";
}

void ResumeLogic::on_foreign_goal(double) {
  if (goal_) forget("replaced by another goal");
}

void ResumeLogic::on_trust(double t, bool ok) {
  if (ok && !trust_ok_) ok_since_ = t;
  if (!ok) {
    ok_since_.reset();
    if (trust_ok_ || !lost_since_) lost_since_ = t;
  } else {
    lost_since_.reset();
  }
  trust_ok_ = ok;
}

void ResumeLogic::on_refine_state(double t, const std::string& state) {
  refine_ = state;
  if (state == "RELOCALIZING" || state == "CONVERGING") last_reloc_t_ = t;
}

void ResumeLogic::on_goal_ended(double t, Outcome outcome) {
  if (!goal_) return;
  if (outcome == Outcome::SUCCEEDED) {
    forget("succeeded");
  } else if (trust_ok_) {
    forget(std::string(lower(outcome)) + " while localized");
  } else if (!lost_since_ || t - *lost_since_ < p_.min_loss_s - 1e-9) {
    forget(std::string(lower(outcome)) + " during a short trust blip -- not the gate's cancel");
  } else {
    pending_ = true;
    pending_t_ = std::make_pair(t, *lost_since_);
    last_decision_ = std::string(lower(outcome)) + " during localization loss -> pending";
  }
}

void ResumeLogic::on_operator_cancel(double, const std::string& reason, const std::string& goal_id) {
  if (!goal_) return;
  if (!goal_id.empty() && !related(goal_->id, goal_id)) {  // a user's cancel of an earlier goal
    last_decision_ = "kept (gate cancel of " + goal_id + ")";
    return;
  }
  forget("gate cancel: " + reason);
}

std::optional<Goal> ResumeLogic::should_resend(double t) {
  if (!pending_ || !goal_) return std::nullopt;
  if (resumes_ >= p_.max_resumes) {
    forget("already resumed " + std::to_string(resumes_) + " times");
    return std::nullopt;
  }
  if (t - pending_t_->first > p_.pending_timeout_s) {
    char b[64]; std::snprintf(b, sizeof b, "pending longer than %.0f s", p_.pending_timeout_s);
    forget(b);
    return std::nullopt;
  }
  if (!last_reloc_t_ || *last_reloc_t_ < pending_t_->second) return std::nullopt;  // not relocalized since the loss
  if (!trust_ok_ || !ok_since_ || t - *ok_since_ < p_.settle_s - 1e-9) return std::nullopt;
  if (refine_ != "TRACKING") return std::nullopt;
  pending_ = false;
  ++resumes_;
  last_decision_ = "resend (" + std::to_string(resumes_) + "/" + std::to_string(p_.max_resumes) + ")";
  return goal_;
}

}  // namespace goal_resume_dora
