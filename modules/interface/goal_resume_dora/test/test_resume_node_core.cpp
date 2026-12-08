// ResumeNodeCore: the Dora node's side of goal_resume -- every goal enters here and is forwarded; user goals are
// tracked (resumable), other sources are foreign (ORS retries its own goals); only the tracked goal's terminal status
// counts; a trust status older than trust_stale_s counts as lost. EndToEnd mirrors test_goal_resume_node.py.
#include <cmath>
#include <functional>
#include <vector>

#include <gtest/gtest.h>

#include "resume_node_core.h"

using namespace goal_resume_dora;

namespace {
double r6(double x) { return std::round(x * 1e6) / 1e6; }
Goal userGoal(double x, double y) { Goal g; g.x = x; g.y = y; g.yaw = 0; g.source = "user"; return g; }
// Run 0.05 s steps over [t0, t1): feed() at every step (trust / refine), tick at every 0.1 s; collect resends.
std::vector<Goal> run(ResumeNodeCore& c, double t0, double t1, const std::function<void(double)>& feed) {
  std::vector<Goal> out;
  for (long k = std::lround(t0 * 20); k < std::lround(t1 * 20); ++k) {  // 0.05 s steps, tick on every other one
    const double t = r6(k * 0.05);
    feed(t);
    if (k % 2 == 0)
      if (auto g = c.tick(t)) out.push_back(*g);
  }
  return out;
}
}  // namespace

TEST(ResumeNodeCore, LegacyGoalGetsIdAndUserSource) {
  ResumeNodeCore c({}); Goal g; g.x = 1; g.y = 2;
  const Goal f = c.on_goal_msg(0.0, g);
  EXPECT_EQ(f.id, "g1"); EXPECT_EQ(f.source, "user"); EXPECT_DOUBLE_EQ(f.x, 1); EXPECT_DOUBLE_EQ(f.y, 2);
}

TEST(ResumeNodeCore, EndToEndLossCancelResendOnce) {
  ResumeNodeCore c({});
  int trust = 0; std::string state = "TRACKING";
  auto feed = [&](double t) { c.on_trust(t, trust); c.on_refine_state(t, state); };
  run(c, 0.0, 1.0, feed);
  const Goal g1 = c.on_goal_msg(1.0, userGoal(1.5, -0.5));
  c.on_goal_status(1.05, g1.id, "ACTIVE");
  EXPECT_TRUE(run(c, 1.0, 2.0, feed).empty());
  // 1) loss -> the gate's cancel 2.2 s later -> CONVERGING alone does not resend -> TRACKING + trusted: resent once
  trust = 2; state = "RELOCALIZING";
  EXPECT_TRUE(run(c, 2.0, 4.2, feed).empty());
  c.on_goal_status(4.2, g1.id, "CANCELED");
  EXPECT_TRUE(run(c, 4.2, 5.2, feed).empty());
  state = "CONVERGING";
  EXPECT_TRUE(run(c, 5.2, 6.2, feed).empty());
  trust = 0; state = "TRACKING";
  const auto re = run(c, 6.2, 9.0, feed);
  ASSERT_EQ(re.size(), 1u);
  EXPECT_DOUBLE_EQ(re[0].x, 1.5); EXPECT_DOUBLE_EQ(re[0].y, -0.5);
  EXPECT_EQ(re[0].id, g1.id + "-r1"); EXPECT_EQ(re[0].source, "resume");
  c.on_goal_status(9.0, re[0].id, "ACTIVE");
  // 2) the user cancels while localized -> a later loss / recovery must not resend it
  c.on_goal_status(10.0, re[0].id, "CANCELED");
  trust = 2; EXPECT_TRUE(run(c, 10.0, 11.0, feed).empty());
  trust = 0; EXPECT_TRUE(run(c, 11.0, 15.0, feed).empty());
}

TEST(ResumeNodeCore, BridgeGoalIsForeign) {
  ResumeNodeCore c({});
  int trust = 0; std::string state = "TRACKING";
  auto feed = [&](double t) { c.on_trust(t, trust); c.on_refine_state(t, state); };
  run(c, 0.0, 1.0, feed);
  const Goal u = c.on_goal_msg(1.0, userGoal(1, 0));
  Goal b = userGoal(2, 0); b.source = "bridge";
  const Goal fb = c.on_goal_msg(1.5, b);
  EXPECT_EQ(fb.source, "bridge");
  trust = 2; state = "RELOCALIZING"; run(c, 2.0, 4.2, feed);
  c.on_goal_status(4.2, u.id, "CANCELED"); c.on_goal_status(4.2, fb.id, "CANCELED");
  trust = 0; state = "TRACKING";
  EXPECT_TRUE(run(c, 4.2, 10.0, feed).empty());
}

TEST(ResumeNodeCore, StatusOfOtherGoalIgnored) {
  ResumeNodeCore c({});
  int trust = 0; std::string state = "TRACKING";
  auto feed = [&](double t) { c.on_trust(t, trust); c.on_refine_state(t, state); };
  run(c, 0.0, 1.0, feed);
  const Goal g1 = c.on_goal_msg(1.0, userGoal(1, 0));
  const Goal g2 = c.on_goal_msg(1.5, userGoal(2, 0));   // replaces g1
  trust = 2; state = "RELOCALIZING"; run(c, 2.0, 4.2, feed);
  c.on_goal_status(4.2, g1.id, "CANCELED");              // the old goal's (late) end: not ours any more
  trust = 0; state = "TRACKING";
  EXPECT_TRUE(run(c, 4.2, 10.0, feed).empty());
  (void)g2;
}

TEST(ResumeNodeCore, TrustSilenceCountsAsLost) {
  ResumeNodeCore c({}, 1.0);
  bool talk = true; std::string state = "TRACKING";
  auto feed = [&](double t) { if (talk) c.on_trust(t, 0); c.on_refine_state(t, state); };
  run(c, 0.0, 1.0, feed);
  const Goal g = c.on_goal_msg(1.0, userGoal(1, 0));
  run(c, 1.0, 2.0, feed);
  talk = false;                                          // loc_trust silent from 2.0 -> lost at the first tick > 3.0
  run(c, 2.0, 4.0, feed);
  state = "RELOCALIZING"; run(c, 4.0, 5.5, feed);
  c.on_goal_status(5.5, g.id, "CANCELED");
  talk = true; state = "TRACKING";
  const auto re = run(c, 5.5, 9.0, feed);
  ASSERT_EQ(re.size(), 1u); EXPECT_EQ(re[0].id, g.id + "-r1");
}

// Final review: loc_trust goes silent (every input stopped). The gate cancels 0.5 s (stale) + 2.0 s after the last
// status, give or take a tick, and goal_resume's 1 s staleness + min_loss_s 1.5 s add up to the same 2.5 s -- the loss
// must count from the silence (the last status received), not from the tick that noticed it, or the resume depends on
// the timer phase (about half the cases were forgotten as "a short trust blip").
TEST(ResumeNodeCore, TrustSilenceResumeIndependentOfPhase) {
  int cases = 0, resumed_once = 0;
  for (int ph = 0; ph < 10; ++ph)
    for (int cancel_cs : {245, 250, 255, 260}) {   // cancel this many 0.01 s after the last status (at 2.00 s)
      ResumeNodeCore c({}, 1.0);
      Goal g; g.x = 1; g.y = 0; g.source = "user";
      std::string id; int resends = 0;
      for (int n = 0; n <= 1000; ++n) {            // 0.01 s steps
        const double t = n * 0.01;
        if (n % 10 == 0 && (n <= 200 || n >= 600)) c.on_trust(t, 0);
        if (n % 50 == 0) c.on_refine_state(t, n < 300 ? "TRACKING" : n < 600 ? "RELOCALIZING" : "TRACKING");
        if (n == 50) id = c.on_goal_msg(t, g).id;
        if (n == 200 + cancel_cs) c.on_goal_status(t, id, "CANCELED");
        if (n >= ph && (n - ph) % 10 == 0 && c.tick(t)) ++resends;
      }
      ++cases; resumed_once += resends == 1;
    }
  EXPECT_EQ(resumed_once, cases);
}

// Plan 7 M5b: the gate's cancel on disarm / estop / chassis disarm makes goal_resume forget the goal (no resend after
// re-arming); its loc_lost cancel does not.
namespace {
struct Rig {
  ResumeNodeCore c{ResumeParams{}};
  int trust = 0; std::string state = "TRACKING";
  std::function<void(double)> feed = [this](double t) { c.on_trust(t, trust); c.on_refine_state(t, state); };
  // A user goal ACTIVE at t0 + 0.05, localization lost from t0 + 1.0 (RELOCALIZING), returns *after* the caller ends it.
  Goal startAndLose(double t0, double x) {
    run(c, t0 - 1.0, t0, feed);
    const Goal g = c.on_goal_msg(t0, userGoal(x, 0.0));
    c.on_goal_status(t0 + 0.05, g.id, "ACTIVE");
    run(c, t0, t0 + 1.0, feed);
    trust = 2; state = "RELOCALIZING";
    run(c, t0 + 1.0, t0 + 3.2, feed);   // lost for 2.2 s (> min_loss_s 1.5)
    return g;
  }
  std::vector<Goal> recover(double t0, double t1) {
    state = "CONVERGING"; run(c, t0, t0 + 1.0, feed);
    trust = 0; state = "TRACKING"; return run(c, t0 + 1.0, t1, feed);
  }
};
}  // namespace

TEST(ResumeNodeCore, GateDisarmDuringLossForgetsGoal) {
  Rig r; const Goal g = r.startAndLose(1.0, 1.5);
  r.c.on_gate_cancel(4.2, "disarm");              // the gate's cancel first, then the controller's CANCELED
  r.c.on_goal_status(4.25, g.id, "CANCELED");
  EXPECT_TRUE(r.recover(4.25, 12.0).empty());
}

TEST(ResumeNodeCore, GateDisarmWhilePendingNoResend) {
  Rig r; const Goal g = r.startAndLose(1.0, 1.5);
  r.c.on_goal_status(4.2, g.id, "CANCELED");      // loc_lost cancel: pending
  r.c.on_gate_cancel(4.5, "estop");               // then the operator's e-stop
  EXPECT_TRUE(r.recover(4.5, 12.0).empty());
}

TEST(ResumeNodeCore, NewUserGoalAfterGateCancelIsTracked) {
  Rig r; const Goal g = r.startAndLose(1.0, 1.5);
  r.c.on_goal_status(4.2, g.id, "CANCELED");
  r.c.on_gate_cancel(4.5, "chassis:rc_override");
  EXPECT_TRUE(r.recover(4.5, 12.0).empty());
  const Goal g2 = r.startAndLose(13.0, 3.0);      // a new goal after re-arming: resumable as before
  r.c.on_goal_status(16.2, g2.id, "CANCELED");
  const auto re = r.recover(16.2, 24.0);
  ASSERT_EQ(re.size(), 1u);
  EXPECT_EQ(re[0].id, g2.id + "-r1"); EXPECT_DOUBLE_EQ(re[0].x, 3.0);
}

TEST(ResumeNodeCore, LocLostGateCancelKeepsResume) {
  Rig r; const Goal g = r.startAndLose(1.0, 1.5);
  r.c.on_gate_cancel(4.2, "loc_lost"); r.c.on_gate_cancel(4.2, "");
  r.c.on_goal_status(4.2, g.id, "CANCELED");
  const auto re = r.recover(4.2, 12.0);
  ASSERT_EQ(re.size(), 1u);
  EXPECT_EQ(re[0].id, g.id + "-r1");
}

// Review 2026-11-29 (Codex): a user's cancel names its goal; one naming an earlier goal leaves this one resumable.
TEST(ResumeNodeCore, UserCancelOfAnEarlierGoalKeepsResume) {
  Rig r; const Goal g = r.startAndLose(1.0, 1.5);
  r.c.on_gate_cancel(4.1, "user", "earlier");
  r.c.on_gate_cancel(4.2, "loc_lost");
  r.c.on_goal_status(4.2, g.id, "CANCELED");
  const auto re = r.recover(4.2, 12.0);
  ASSERT_EQ(re.size(), 1u);
  EXPECT_EQ(re[0].id, g.id + "-r1");
}

TEST(ResumeNodeCore, UserCancelOfThisGoalOrItsResendForgetsIt) {
  for (const std::string which : {"goal", "resend", "any"}) {
    Rig r; const Goal g = r.startAndLose(1.0, 1.5);
    const std::string gid = which == "goal" ? g.id : which == "resend" ? g.id + "-r1" : std::string();
    r.c.on_gate_cancel(4.2, "user", gid);
    r.c.on_goal_status(4.25, g.id, "CANCELED");
    EXPECT_TRUE(r.recover(4.25, 12.0).empty()) << which;
  }
}

TEST(ResumeNodeCore, SdkMetadataSurvivesForwardWithResumeDisabled) {
  ResumeParams p; p.max_resumes=0; ResumeNodeCore core(p);
  Goal g;g.id="sdk-goal";g.source="sdk";g.x=1;g.y=2;g.frame="map";g.execution={{"backend_instance","instance"},{"control_epoch","2"}};
  auto forwarded=core.on_goal_msg(0,g);
  EXPECT_EQ(forwarded.execution,g.execution);EXPECT_EQ(forwarded.frame,"map");
  core.on_trust(0,0);core.on_trust(1,2);core.on_gate_cancel(2,"loc_lost");core.on_refine_state(3,"RELOCALIZING");core.on_refine_state(4,"TRACKING");core.on_trust(4,0);
  EXPECT_FALSE(core.tick(10).has_value());
}
