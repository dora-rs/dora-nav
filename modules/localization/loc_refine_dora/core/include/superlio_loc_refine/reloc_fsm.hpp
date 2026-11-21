// Plan 5c (spec §4.2, §4.4): when to relocalize, when to publish the result, and who wins. ROS-free.
//   WAIT_DATA -> RELOCALIZING -> (accepted) -> CONVERGING -> TRACKING; TRACKING -(trust lost >= lost_trigger_s)->
//   RELOCALIZING. A manual initial pose (RViz) always wins: -> CONVERGING, any solve in flight is discarded.
// trust_ok is loc_trust's verdict (status 0). Times are seconds on one clock.
#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "superlio_loc_refine/reloc_solver.hpp"

namespace superlio_loc_refine {

enum class RelocState { WAIT_DATA, RELOCALIZING, CONVERGING, TRACKING, FAILED };
std::string to_string(RelocState s);

struct FsmParams {
  double lost_trigger_s = 2.0;      // TRACKING: trust lost this long -> relocalize (short dips ignored)
  double converge_timeout_s = 10.0; // CONVERGING: no trust after this long -> relocalize again
  double min_converging_s = 1.0;    // CONVERGING: an "ok" earlier than this is stale (loc_trust needs 2 s to settle)
  int max_attempts = 5;             // rejected / unconverged attempts in a row -> FAILED
  double failed_retry_s = 10.0;     // FAILED: one more attempt this often
  double agree_m = 0.3;             // an accepted result this close to a localized mcl_3dl is not published
  double agree_deg = 10.0;
};

struct FsmAction {
  bool start_solve = false;         // caller: run RelocSolver on a fresh scan, tagged current_solve_id()
  bool publish = false;             // caller: publish (x, y, yaw) as the initial pose in map
  double x = 0, y = 0, yaw = 0;
};

class RelocFsm {
 public:
  explicit RelocFsm(FsmParams p) : p_(p) {}
  FsmAction tick(double t, bool data_ready, bool trust_ok);
  FsmAction on_result(double t, uint64_t solve_id, const RelocResult& r,
                      std::optional<std::array<double, 3>> mcl_pose);   // mcl_3dl map->base (x, y, yaw) if known
  void on_manual_initialpose(double t);
  // final review I3: the caller could not start the solve it was asked for (one still running, no solver, stale
  // scan) -- not an attempt; the next tick asks again
  void on_start_refused(double t);
  uint64_t current_solve_id() const { return solve_id_; }
  RelocState state() const { return state_; }
  std::string reason() const { return reason_; }
  bool has_initialpose() const { return has_initialpose_; }
  int attempts() const { return attempts_; }

 private:
  FsmAction start(double t, const char* reason);
  void enter(RelocState s, double t, const char* reason);
  FsmParams p_;
  RelocState state_ = RelocState::WAIT_DATA;
  std::string reason_ = "waiting for scans";
  bool has_initialpose_ = false;
  bool solving_ = false;
  uint64_t solve_id_ = 0;
  int attempts_ = 0;
  double since_ = 0;                 // entry time of the current state
  std::optional<double> lost_since_; // TRACKING: start of the current trust loss
};

}  // namespace superlio_loc_refine
