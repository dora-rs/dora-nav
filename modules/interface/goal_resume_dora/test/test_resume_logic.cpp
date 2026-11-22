// ResumeLogic: superlio_nav/test/test_goal_resume.py ported one to one (same times; names in CamelCase).
#include <gtest/gtest.h>

#include "resume_logic.h"

using namespace goal_resume_dora;

namespace {
Goal goal(const char* id) { Goal g; g.id = id; g.source = "user"; return g; }
const Goal G = goal("goal-A");
bool is(const std::optional<Goal>& o, const Goal& g) { return o && o->id == g.id; }
// trust ok -> lost at t0 -> goal cancelled at t0+2 (cmd_gate) -> relocalized, ok again from t0+6.
void lostAndRecovered(ResumeLogic& lg, double t0) {
  lg.on_trust(t0, false);
  lg.on_refine_state(t0 + 2.5, "RELOCALIZING");
  lg.on_goal_ended(t0 + 2.0, Outcome::CANCELED);
  lg.on_refine_state(t0 + 6.0, "TRACKING");
  lg.on_trust(t0 + 6.0, true);
}
void start(ResumeLogic& lg) { lg.on_trust(0.0, true); lg.on_refine_state(0.0, "TRACKING"); lg.on_goal(0.0, G); }
}  // namespace

TEST(ResumeLogic, LossCancelThenRecoveryResendsOnce) {
  ResumeLogic lg; start(lg);
  lostAndRecovered(lg, 10.0);
  EXPECT_FALSE(lg.should_resend(16.5));
  EXPECT_TRUE(is(lg.should_resend(17.0), G));
  EXPECT_FALSE(lg.should_resend(17.1));
  EXPECT_EQ(lg.resumes(), 1);
}

TEST(ResumeLogic, UserCancelForgetsGoal) {
  ResumeLogic lg; start(lg);
  lg.on_goal_ended(5.0, Outcome::CANCELED);
  lostAndRecovered(lg, 10.0);
  for (double t : {17.0, 20.0, 30.0}) EXPECT_FALSE(lg.should_resend(t)) << t;
}

TEST(ResumeLogic, OrdinaryAbortForgetsGoal) {
  ResumeLogic lg; start(lg);
  lg.on_goal_ended(5.0, Outcome::ABORTED);
  EXPECT_FALSE(lg.should_resend(10.0));
}

TEST(ResumeLogic, NewGoalReplaces) {
  ResumeLogic lg; start(lg);
  lostAndRecovered(lg, 10.0);
  const Goal B = goal("goal-B");
  lg.on_goal(16.5, B);
  EXPECT_FALSE(lg.should_resend(17.0));
  lostAndRecovered(lg, 30.0);
  EXPECT_TRUE(is(lg.should_resend(37.0), B));
}

TEST(ResumeLogic, ForeignGoalForgets) {
  ResumeLogic lg; start(lg);
  lostAndRecovered(lg, 10.0);
  lg.on_foreign_goal(16.5);
  EXPECT_FALSE(lg.should_resend(17.0));
}

TEST(ResumeLogic, SucceededForgets) {
  ResumeLogic lg; start(lg);
  lg.on_goal_ended(5.0, Outcome::SUCCEEDED);
  lostAndRecovered(lg, 10.0);
  EXPECT_FALSE(lg.should_resend(17.0));
}

TEST(ResumeLogic, MaxResumesTwo) {
  ResumeParams p; p.max_resumes = 2;
  ResumeLogic lg(p); start(lg);
  int k = 0;
  for (double t0 : {10.0, 30.0, 50.0}) {
    lostAndRecovered(lg, t0);
    const auto got = lg.should_resend(t0 + 7.0);
    if (k < 2) EXPECT_TRUE(is(got, G)) << k; else EXPECT_FALSE(got) << k;
    ++k;
  }
  EXPECT_EQ(lg.resumes(), 2);
}

TEST(ResumeLogic, WaitsForTrackingAndSettle) {
  ResumeLogic lg; start(lg);
  lg.on_trust(10.0, false); lg.on_refine_state(12.0, "RELOCALIZING"); lg.on_goal_ended(12.0, Outcome::CANCELED);
  lg.on_trust(15.0, true);
  EXPECT_FALSE(lg.should_resend(17.0));
  lg.on_refine_state(17.5, "CONVERGING");
  EXPECT_FALSE(lg.should_resend(18.0));
  lg.on_refine_state(18.5, "TRACKING");
  EXPECT_TRUE(is(lg.should_resend(18.6), G));
}

TEST(ResumeLogic, TrustDroppingAgainBeforeResendWaits) {
  ResumeLogic lg; start(lg);
  lostAndRecovered(lg, 10.0);
  lg.on_trust(16.6, false);
  EXPECT_FALSE(lg.should_resend(17.0));
  lg.on_trust(18.0, true);
  EXPECT_FALSE(lg.should_resend(18.5));
  EXPECT_TRUE(is(lg.should_resend(19.0), G));
}

TEST(ResumeLogic, NoGoalNoResend) {
  ResumeLogic lg; lg.on_trust(0.0, true); lg.on_refine_state(0.0, "TRACKING");
  lg.on_goal_ended(5.0, Outcome::CANCELED);
  EXPECT_FALSE(lg.should_resend(10.0));
}

TEST(ResumeLogic, CancelDuringTrustBlipNotResumed) {
  ResumeLogic lg; start(lg);
  lg.on_trust(10.0, false);
  lg.on_goal_ended(10.5, Outcome::CANCELED);
  lg.on_trust(11.0, true);
  for (double t : {12.5, 15.0, 30.0}) EXPECT_FALSE(lg.should_resend(t)) << t;
}

TEST(ResumeLogic, RequiresRelocalizationAfterLoss) {
  ResumeLogic lg; start(lg);
  lg.on_trust(10.0, false);
  lg.on_goal_ended(12.0, Outcome::CANCELED);
  lg.on_trust(13.0, true);
  EXPECT_FALSE(lg.should_resend(15.0));
}

TEST(ResumeLogic, PendingGoalExpires) {
  ResumeParams p; p.pending_timeout_s = 120.0;
  ResumeLogic lg(p); start(lg);
  lg.on_trust(10.0, false); lg.on_refine_state(12.5, "RELOCALIZING"); lg.on_goal_ended(12.0, Outcome::CANCELED);
  lg.on_refine_state(200.0, "TRACKING"); lg.on_trust(200.0, true);
  EXPECT_FALSE(lg.should_resend(202.0));
}
