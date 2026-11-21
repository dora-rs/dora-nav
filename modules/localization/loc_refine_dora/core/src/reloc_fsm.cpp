// Plan 5c: RelocFsm -- see reloc_fsm.hpp.
#include "superlio_loc_refine/reloc_fsm.hpp"

#include <cmath>

namespace superlio_loc_refine {

std::string to_string(RelocState s) {
  switch (s) {
    case RelocState::WAIT_DATA: return "WAIT_DATA";
    case RelocState::RELOCALIZING: return "RELOCALIZING";
    case RelocState::CONVERGING: return "CONVERGING";
    case RelocState::TRACKING: return "TRACKING";
    case RelocState::FAILED: return "FAILED";
  }
  return "?";
}

void RelocFsm::enter(RelocState s, double t, const char* reason) {
  state_ = s;
  since_ = t;
  reason_ = reason;
  lost_since_.reset();
}

FsmAction RelocFsm::start(double t, const char* reason) {
  enter(RelocState::RELOCALIZING, t, reason);
  ++solve_id_;
  ++attempts_;
  solving_ = true;
  FsmAction a;
  a.start_solve = true;
  return a;
}

FsmAction RelocFsm::tick(double t, bool data_ready, bool trust_ok) {
  switch (state_) {
    case RelocState::WAIT_DATA:
      if (data_ready) { attempts_ = 0; return start(t, "boot: no initial pose"); }
      break;
    case RelocState::RELOCALIZING:
      if (!solving_ && data_ready) return start(t, reason_.c_str());
      break;
    case RelocState::CONVERGING:
      // Task 9 fix: a loc_trust "ok" from before the new pose can still look fresh -- ignore it at first
      if (trust_ok && t - since_ >= p_.min_converging_s - 1e-9) { enter(RelocState::TRACKING, t, "ok"); attempts_ = 0; break; }
      if (t - since_ >= p_.converge_timeout_s - 1e-9) {
        if (attempts_ >= p_.max_attempts) { enter(RelocState::FAILED, t, "did not converge"); break; }
        return start(t, "did not converge");
      }
      break;
    case RelocState::TRACKING:
      if (trust_ok) { lost_since_.reset(); break; }
      if (!lost_since_) lost_since_ = t;
      if (t - *lost_since_ >= p_.lost_trigger_s - 1e-9) { attempts_ = 0; return start(t, "localization lost"); }
      break;
    case RelocState::FAILED:
      if (trust_ok) { enter(RelocState::TRACKING, t, "ok"); attempts_ = 0; break; }
      if (t - since_ >= p_.failed_retry_s - 1e-9) { attempts_ = p_.max_attempts - 1; return start(t, "retry after failure"); }
      break;
  }
  return {};
}

FsmAction RelocFsm::on_result(double t, uint64_t id, const RelocResult& r, std::optional<std::array<double, 3>> mcl) {
  if (state_ != RelocState::RELOCALIZING || id != solve_id_ || !solving_) return {};   // stale / superseded
  solving_ = false;
  if (!r.accepted) {
    if (attempts_ >= p_.max_attempts) { enter(RelocState::FAILED, t, "rejected"); return {}; }
    return start(t, "rejected, retrying");
  }
  if (has_initialpose_ && mcl) {
    const double dxy = std::hypot((*mcl)[0] - r.x, (*mcl)[1] - r.y);
    const double dyaw = std::abs(std::remainder((*mcl)[2] - r.yaw, 2 * M_PI));
    if (dxy < p_.agree_m && dyaw < p_.agree_deg * M_PI / 180.0) {
      enter(RelocState::CONVERGING, t, "agrees with mcl_3dl, not published");
      return {};
    }
  }
  has_initialpose_ = true;
  enter(RelocState::CONVERGING, t, "published");
  FsmAction a;
  a.publish = true;
  a.x = r.x; a.y = r.y; a.yaw = r.yaw;
  return a;
}

void RelocFsm::on_start_refused(double) {
  if (!solving_) return;
  solving_ = false;
  if (attempts_ > 0) --attempts_;
}

void RelocFsm::on_manual_initialpose(double t) {
  has_initialpose_ = true;
  solving_ = false;
  ++solve_id_;          // any solve in flight is now stale
  attempts_ = 0;
  enter(RelocState::CONVERGING, t, "manual initial pose");
}

}  // namespace superlio_loc_refine
