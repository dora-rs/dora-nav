// Plan 5c Task 3: RelocFsm -- when to relocalize, when to publish, and who wins (spec §4.2, §4.4).
#include <gtest/gtest.h>
#include "superlio_loc_refine/reloc_fsm.hpp"

using namespace superlio_loc_refine;

static RelocResult ok_at(double x, double y, double yaw) {
  RelocResult r; r.accepted = true; r.reason = "ok"; r.x = x; r.y = y; r.yaw = yaw; return r;
}
static RelocResult rejected() { RelocResult r; r.accepted = false; r.reason = "ambiguous"; return r; }

// drives a fresh FSM to TRACKING at t = 5 (boot solve accepted at (1, 2, 0.5), trust ok at t = 5)
static RelocFsm tracking() {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  f.on_result(2.0, f.current_solve_id(), ok_at(1, 2, 0.5), std::nullopt);
  f.tick(5.0, true, true);
  return f;
}

TEST(RelocFsm, boot_without_initialpose_solves_and_publishes) {
  RelocFsm f{FsmParams{}};
  EXPECT_FALSE(f.tick(0.0, false, false).start_solve);
  EXPECT_EQ(f.state(), RelocState::WAIT_DATA);
  EXPECT_TRUE(f.tick(1.0, true, false).start_solve);
  EXPECT_EQ(f.state(), RelocState::RELOCALIZING);
  const FsmAction a = f.on_result(2.0, f.current_solve_id(), ok_at(1, 2, 0.5), std::nullopt);
  EXPECT_TRUE(a.publish);
  EXPECT_DOUBLE_EQ(a.x, 1); EXPECT_DOUBLE_EQ(a.y, 2); EXPECT_DOUBLE_EQ(a.yaw, 0.5);
  EXPECT_EQ(f.state(), RelocState::CONVERGING);
  EXPECT_TRUE(f.has_initialpose());
  f.tick(5.0, true, true);
  EXPECT_EQ(f.state(), RelocState::TRACKING);
}

TEST(RelocFsm, one_solve_at_a_time) {
  RelocFsm f{FsmParams{}};
  EXPECT_TRUE(f.tick(1.0, true, false).start_solve);
  EXPECT_FALSE(f.tick(1.1, true, false).start_solve);   // still waiting for the result
}

TEST(RelocFsm, converging_after_accept_does_not_retrigger) {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  f.on_result(2.0, f.current_solve_id(), ok_at(1, 2, 0.5), std::nullopt);
  for (double t = 2.1; t < 2.0 + 8.0; t += 0.1) EXPECT_FALSE(f.tick(t, true, false).start_solve) << t;
  EXPECT_EQ(f.state(), RelocState::CONVERGING);
}

TEST(RelocFsm, converge_timeout_relocalizes) {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  f.on_result(2.0, f.current_solve_id(), ok_at(1, 2, 0.5), std::nullopt);
  EXPECT_TRUE(f.tick(12.1, true, false).start_solve);   // 10 s converging without trust
  EXPECT_EQ(f.state(), RelocState::RELOCALIZING);
}

TEST(RelocFsm, short_trust_dip_in_tracking_ignored) {
  RelocFsm f = tracking();
  for (double t = 6.0; t <= 7.5; t += 0.1) EXPECT_FALSE(f.tick(t, true, false).start_solve);
  f.tick(7.6, true, true);
  EXPECT_EQ(f.state(), RelocState::TRACKING);
  EXPECT_FALSE(f.tick(8.0, true, false).start_solve);   // a new dip starts its timer from zero
  EXPECT_EQ(f.state(), RelocState::TRACKING);
}

TEST(RelocFsm, sustained_loss_in_tracking_relocalizes) {
  RelocFsm f = tracking();
  EXPECT_FALSE(f.tick(6.0, true, false).start_solve);
  EXPECT_FALSE(f.tick(7.9, true, false).start_solve);
  EXPECT_TRUE(f.tick(8.0, true, false).start_solve);    // lost_trigger_s 2.0
  EXPECT_EQ(f.state(), RelocState::RELOCALIZING);
}

TEST(RelocFsm, agreeing_result_not_published) {
  RelocFsm f = tracking();
  f.tick(6.0, true, false); f.tick(8.0, true, false);
  const std::array<double, 3> mcl{1.2, 2.1, 0.5 + 5 * M_PI / 180};      // 0.22 m / 5 deg from the result
  const FsmAction a = f.on_result(9.0, f.current_solve_id(), ok_at(1, 2, 0.5), mcl);
  EXPECT_FALSE(a.publish);
  EXPECT_EQ(f.state(), RelocState::CONVERGING);
}

TEST(RelocFsm, disagreeing_result_published) {
  RelocFsm f = tracking();
  f.tick(6.0, true, false); f.tick(8.0, true, false);
  const std::array<double, 3> mcl{1.5, 2.0, 0.5};                       // 0.5 m off
  EXPECT_TRUE(f.on_result(9.0, f.current_solve_id(), ok_at(1, 2, 0.5), mcl).publish);
  const std::array<double, 3> mcl_yaw{1.0, 2.0, 0.5 + 20 * M_PI / 180}; // 20 deg off
  RelocFsm g = tracking();
  g.tick(6.0, true, false); g.tick(8.0, true, false);
  EXPECT_TRUE(g.on_result(9.0, g.current_solve_id(), ok_at(1, 2, 0.5), mcl_yaw).publish);
}

TEST(RelocFsm, manual_pose_discards_pending_result) {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  const uint64_t id = f.current_solve_id();
  f.on_manual_initialpose(1.5);
  EXPECT_EQ(f.state(), RelocState::CONVERGING);
  EXPECT_TRUE(f.has_initialpose());
  EXPECT_FALSE(f.on_result(2.0, id, ok_at(1, 2, 0.5), std::nullopt).publish);
  EXPECT_EQ(f.state(), RelocState::CONVERGING);
}

TEST(RelocFsm, never_publishes_rejected_result) {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  const FsmAction a = f.on_result(2.0, f.current_solve_id(), rejected(), std::nullopt);
  EXPECT_FALSE(a.publish);
  EXPECT_TRUE(a.start_solve);                            // next attempt right away
  EXPECT_EQ(f.state(), RelocState::RELOCALIZING);
}

TEST(RelocFsm, max_attempts_then_failed_then_retry) {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  for (int i = 0; i < 4; ++i) EXPECT_TRUE(f.on_result(2.0 + i, f.current_solve_id(), rejected(), std::nullopt).start_solve);
  EXPECT_FALSE(f.on_result(6.0, f.current_solve_id(), rejected(), std::nullopt).start_solve);   // 5th rejection
  EXPECT_EQ(f.state(), RelocState::FAILED);
  EXPECT_FALSE(f.tick(15.9, true, false).start_solve);
  EXPECT_TRUE(f.tick(16.0, true, false).start_solve);   // failed_retry_s 10
  EXPECT_EQ(f.state(), RelocState::RELOCALIZING);
  EXPECT_FALSE(f.on_result(17.0, f.current_solve_id(), rejected(), std::nullopt).start_solve);  // one try per retry
  EXPECT_EQ(f.state(), RelocState::FAILED);
}

TEST(RelocFsm, failed_recovers_when_trust_ok) {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  for (int i = 0; i < 5; ++i) f.on_result(2.0 + i, f.current_solve_id(), rejected(), std::nullopt);
  ASSERT_EQ(f.state(), RelocState::FAILED);
  f.on_manual_initialpose(8.0);                          // the user helps in RViz
  f.tick(12.0, true, true);
  EXPECT_EQ(f.state(), RelocState::TRACKING);
}

TEST(RelocFsm, state_names) {
  EXPECT_EQ(to_string(RelocState::WAIT_DATA), "WAIT_DATA");
  EXPECT_EQ(to_string(RelocState::RELOCALIZING), "RELOCALIZING");
  EXPECT_EQ(to_string(RelocState::CONVERGING), "CONVERGING");
  EXPECT_EQ(to_string(RelocState::TRACKING), "TRACKING");
  EXPECT_EQ(to_string(RelocState::FAILED), "FAILED");
}

// Task 9 (on the robot): right after a manual pose, loc_refine still held a loc_trust "ok" from before the click
// (fresh < 1 s) -> CONVERGING ended at once -> TRACKING -> 2 s later "localization lost" -> it relocalized and
// overrode the manual pose. An ok inside min_converging_s cannot be real (loc_trust needs 2 s of settling).
TEST(RelocFsm, stale_ok_right_after_manual_pose_is_ignored) {
  RelocFsm f = tracking();
  f.on_manual_initialpose(10.0);
  f.tick(10.05, true, true);                            // the pre-click "ok"
  EXPECT_EQ(f.state(), RelocState::CONVERGING);
  for (double t = 10.1; t < 12.0; t += 0.1) EXPECT_FALSE(f.tick(t, true, false).start_solve) << t;
  EXPECT_EQ(f.state(), RelocState::CONVERGING);          // still waiting for mcl_3dl, no relocalization
  f.tick(12.5, true, true);                             // a real ok after settling
  EXPECT_EQ(f.state(), RelocState::TRACKING);
}

TEST(RelocFsm, stale_ok_right_after_publish_is_ignored) {
  RelocFsm f{FsmParams{}};
  f.tick(1.0, true, false);
  f.on_result(2.0, f.current_solve_id(), ok_at(1, 2, 0.5), std::nullopt);
  f.tick(2.05, true, true);
  EXPECT_EQ(f.state(), RelocState::CONVERGING);
  f.tick(3.1, true, true);
  EXPECT_EQ(f.state(), RelocState::TRACKING);
}

// final review I3: the node could not start a solve (previous one still running, or no solver yet) -> the FSM must
// not believe a solve is in flight, or it waits in RELOCALIZING forever
TEST(RelocFsm, refused_start_is_retried) {
  RelocFsm f{FsmParams{}};
  EXPECT_TRUE(f.tick(1.0, true, false).start_solve);
  f.on_start_refused(1.0);
  EXPECT_EQ(f.state(), RelocState::RELOCALIZING);
  EXPECT_TRUE(f.tick(1.1, true, false).start_solve);    // tried again
  EXPECT_EQ(f.attempts(), 1);                           // a refused start is not an attempt
}
