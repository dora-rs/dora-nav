// LocRefineDriver: the ROS loc_refine node's logic (accumulate, data_ready, solve, carry forward, agree with the map
// pose, trust timeout) on data stamps, without ROS (Plan 7 M3 task 4). Synthetic rooms from the core's test scenes.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include <dora_nav/source_basis.hpp>
#include <nlohmann/json.hpp>

#include "driver.h"
#include "driver_config.h"
#include "scene.hpp"

using loc_refine_dora::DriverConfig;
using loc_refine_dora::LocRefineDriver;
using loc_refine_dora::Publish;
using superlio_loc_refine::RelocParams;
using superlio_loc_refine::RelocSolver;
using superlio_loc_refine::RelocState;

namespace {
const scene::Pts& room() { static const scene::Pts m = scene::asymmetric_room(); return m; }
Eigen::Isometry3d odomAt(double x) { Eigen::Isometry3d T = Eigen::Isometry3d::Identity(); T.translation().x() = x; return T; }
double yawDeg(double yaw) { return yaw * 180.0 / M_PI; }

struct Rig {   // robot at map pose `truth` when its odom is the identity; 10 Hz odom + cloud_body
  DriverConfig cfg;
  std::shared_ptr<RelocSolver> solver = std::make_shared<RelocSolver>(room(), RelocParams{});
  std::unique_ptr<LocRefineDriver> d;
  Eigen::Isometry3d truth = scene::pose2d(2.0, 2.5, 0.0);
  explicit Rig(int min_points = 1000) {
    cfg.min_points = min_points;
    d = std::make_unique<LocRefineDriver>(cfg, [s = solver](const std::vector<Eigen::Vector3f>& scan) { return s->solve(scan); },
                                          false);
  }
  std::optional<Publish> step(double t, const Eigen::Isometry3d& odom = Eigen::Isometry3d::Identity(),
                              std::optional<uint64_t> generation = std::nullopt) {
    d->onOdom(t, odom, generation);
    d->onCloudBody(t, scene::scan_from(room(), truth * odom));
    return d->tick(t);
  }
  // run until the first publish; returns its time (or -1)
  double bootPublish(double t_end = 3.0, std::optional<Publish>* out = nullptr) {
    for (double t = 0.0; t < t_end; t += 0.1) {
      auto p = step(t);
      if (p) { if (out) *out = p; return t; }
    }
    return -1;
  }
};
}  // namespace

TEST(DriverConfig, LoadsRosYamlGates) {
  DriverConfig c;
  ASSERT_TRUE(loc_refine_dora::loadDriverConfig(
      std::string(LOC_REFINE_DORA_DIR) + "/../../../tests/golden/tracer_mini/loc_refine_tracer.yaml", c));
  EXPECT_EQ(c.reloc.min_inliers, 5);
  EXPECT_DOUBLE_EQ(c.reloc.min_overlap, 0.75);
  EXPECT_DOUBLE_EQ(c.reloc.ambiguity_margin, 0.20);
  EXPECT_EQ(c.reloc.alt_candidates, 4);          // the YAML value, not the struct default 6
  EXPECT_EQ(c.min_points, 5000u);                // data_ready threshold ...
  EXPECT_EQ(c.reloc.min_points, 500);            // ... is not the solver's min_points
  EXPECT_DOUBLE_EQ(c.fsm.lost_trigger_s, 2.0);
  EXPECT_FALSE(loc_refine_dora::loadDriverConfig("/nonexistent.yaml", c));
}

TEST(LocRefineDriver, BootSolvesAndPublishes) {
  Rig r; std::optional<Publish> p;
  ASSERT_GE(r.bootPublish(3.0, &p), 0.0);
  EXPECT_LT(std::hypot(p->x - 2.0, p->y - 2.5), 0.05);
  EXPECT_LT(std::abs(yawDeg(p->yaw)), 2.0);
  EXPECT_EQ(r.d->state(), RelocState::CONVERGING);
}

TEST(LocRefineDriver, CloudWithoutOdomIsDropped) {
  Rig r;
  for (double t = 0.0; t < 2.0; t += 0.1) {
    r.d->onCloudBody(t, scene::scan_from(room(), r.truth));   // no odom at any of these stamps
    EXPECT_FALSE(r.d->tick(t));
  }
  EXPECT_EQ(r.d->state(), RelocState::WAIT_DATA);
}

TEST(LocRefineDriver, NotEnoughPointsWaits) {
  Rig r(5000);
  for (double t = 0.0; t < 2.0; t += 0.1) {
    r.d->onOdom(t, Eigen::Isometry3d::Identity());
    auto pts = scene::scan_from(room(), r.truth); pts.resize(100);
    r.d->onCloudBody(t, pts);
    EXPECT_FALSE(r.d->tick(t));
  }
  EXPECT_EQ(r.d->state(), RelocState::WAIT_DATA);
}

TEST(LocRefineDriver, CarryForwardUsesOdomNow) {   // the robot drove 0.3 m while the scan was being solved
  Rig r; double t = 0.0;
  for (; t < 3.0 && r.d->state() != RelocState::RELOCALIZING; t += 0.1) EXPECT_FALSE(r.step(t));
  ASSERT_EQ(r.d->state(), RelocState::RELOCALIZING);
  const auto p = r.step(t, odomAt(0.3));            // result consumed now; odom moved 0.3 m along +x (yaw 0)
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->x, 2.3, 0.05); EXPECT_NEAR(p->y, 2.5, 0.05);
}

TEST(LocRefineDriver, AgreeingMapPoseSuppressesPublish) {   // a second solve that agrees with hdl is not published
  Rig r; double t = r.bootPublish();
  ASSERT_GE(t, 0.0);
  for (int k = 0; k < 15; ++k) { t += 0.1; r.d->onTrust(t, true); r.step(t); }   // -> TRACKING
  ASSERT_EQ(r.d->state(), RelocState::TRACKING);
  bool published = false;
  for (int k = 0; k < 40; ++k) {                    // trust says "not ok": after lost_trigger_s a new solve starts
    t += 0.1; r.d->onTrust(t, false); r.d->onMapPose(t, 2.0, 2.5, 0.0);
    published |= r.step(t).has_value();
  }
  EXPECT_FALSE(published);
  EXPECT_EQ(r.d->reason(), "agrees with mcl_3dl, not published");
}

TEST(LocRefineDriver, StaleTrustCountsAsLost) {   // no trust messages at all for > trust_stale_s + lost_trigger_s
  Rig r; double t = r.bootPublish();
  ASSERT_GE(t, 0.0);
  for (int k = 0; k < 15; ++k) { t += 0.1; r.d->onTrust(t, true); r.step(t); }
  ASSERT_EQ(r.d->state(), RelocState::TRACKING);
  bool lost = false;
  for (int k = 0; k < 40 && !lost; ++k) { t += 0.1; r.step(t); lost = r.d->reason() == "localization lost"; }
  EXPECT_TRUE(lost);
}

TEST(LocRefineDriver, ManualInitialPoseCancelsSolve) {
  Rig r; double t = 0.0;
  for (; t < 3.0 && r.d->state() != RelocState::RELOCALIZING; t += 0.1) r.step(t);
  ASSERT_EQ(r.d->state(), RelocState::RELOCALIZING);
  r.d->onManualInitialPose(t);
  EXPECT_FALSE(r.step(t + 0.1));                    // the finished solve is superseded
  EXPECT_EQ(r.d->state(), RelocState::CONVERGING);
  EXPECT_EQ(r.d->reason(), "manual initial pose");
}

TEST(LocRefineDriver, ResultJsonHasRosKeys) {
  Rig r; ASSERT_GE(r.bootPublish(), 0.0);
  const auto lines = r.d->takeResults();
  ASSERT_EQ(lines.size(), 1u);
  for (const char* k : {"\"solve_id\"", "\"accepted\": true", "\"reason\": \"ok\"", "\"published\": true", "\"x\"",
                        "\"inliers\"", "\"overlap\"", "\"second_overlap\"", "\"ms\"", "\"x_scan\"", "\"t_scan\"",
                        "\"t_first_scan\"", "\"t_now\"", "\"t_published\"", "\"state\": \"CONVERGING\""})
    EXPECT_NE(lines[0].find(k), std::string::npos) << k;
  EXPECT_TRUE(r.d->takeResults().empty());
}

// --- final review fixes ---
TEST(LocRefineDriver, ClockJumpResets) {   // I2: bag loop / sensor clock reset: back to WAIT_DATA, boots again
  Rig r; double t = r.bootPublish();
  ASSERT_GE(t, 0.0);
  EXPECT_EQ(r.d->state(), RelocState::CONVERGING);
  std::optional<Publish> again;
  for (double tb = 0.0; tb < 3.0 && !again; tb += 0.1) {   // stamps start over at 0 (were ~1-2 s)
    again = r.step(2 * tb);                  // still behind the old stamps at first
    if (tb == 0.0) EXPECT_EQ(r.d->state(), RelocState::WAIT_DATA) << r.d->reason();
  }
  EXPECT_TRUE(again.has_value());
}

TEST(LocRefineDriver, OdomGapResets) {   // I2: Super-LIO restarted (new odom frame) without a clock jump
  Rig r; double t = r.bootPublish();
  ASSERT_GE(t, 0.0);
  r.step(t + 1.0);                          // 1 s gap > 0.5 s
  EXPECT_EQ(r.d->state(), RelocState::WAIT_DATA) << r.d->reason();
}

// P4B shakedown 4 pause_hdl: Super-LIO restarted (source generation advanced) with no 0.5 s odom gap. loc_trust resets
// on the generation change and waits for an initial pose, so loc_refine must restart too and boot-publish.
TEST(LocRefineDriver, OdomGenerationChangeResets) {
  Rig r; double t = 0.0; std::optional<Publish> p;
  for (; t < 3.0 && !p; t += 0.1) p = r.step(t, Eigen::Isometry3d::Identity(), 0);
  ASSERT_TRUE(p.has_value());
  r.step(t, Eigen::Isometry3d::Identity(), 0);
  EXPECT_EQ(r.d->restarts(), 0u);                   // the same generation is not a restart
  r.step(t + 0.1, Eigen::Isometry3d::Identity(), 1);   // 100 ms later, new generation
  EXPECT_EQ(r.d->state(), RelocState::WAIT_DATA) << r.d->reason();
  EXPECT_EQ(r.d->restarts(), 1u);
}

TEST(LocRefineDriver, GenerationRestartPublishesDespiteAgreeingMapPose) {   // the boot path does not defer to hdl
  Rig r; double t = 0.0; std::optional<Publish> p;
  for (; t < 3.0 && !p; t += 0.1) p = r.step(t, Eigen::Isometry3d::Identity(), 0);
  ASSERT_TRUE(p.has_value());
  for (int k = 0; k < 15; ++k) { t += 0.1; r.d->onTrust(t, true); r.step(t, Eigen::Isometry3d::Identity(), 0); }
  ASSERT_EQ(r.d->state(), RelocState::TRACKING);
  std::optional<Publish> again;
  for (int k = 0; k < 40 && !again; ++k) {
    t += 0.1; r.d->onTrust(t, false); r.d->onMapPose(t, 2.0, 2.5, 0.0);
    again = r.step(t, Eigen::Isometry3d::Identity(), 1);
  }
  EXPECT_TRUE(again.has_value()) << r.d->reason();
}

TEST(LocRefineDriver, OdomGenerationFromSourceBasis) {
  dora_nav::source::Basis b;
  b.source_id = "super_lio"; b.source_instance = "lio-1"; b.boot_id = "boot-1"; b.config_revision = "r1";
  b.generation = 3; b.seq = 9; b.simulated = true; b.valid = false; b.reason = "incomplete_consumption";
  nlohmann::json odom = {{"header", {{"timestamp", 1.5}, {"frame_id", "odom"}}},
                         {"pose", {{"position", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}},
                                   {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}}},
                         {"basis", dora_nav::source::encode_basis(b)}};
  EXPECT_EQ(loc_refine_dora::odomGeneration(odom.dump()), std::optional<uint64_t>(3));
  odom.erase("basis");
  EXPECT_EQ(loc_refine_dora::odomGeneration(odom.dump()), std::nullopt);   // legacy odom: the gap rule alone
  EXPECT_EQ(loc_refine_dora::odomGeneration("not json"), std::nullopt);
}

TEST(LocRefineDriver, ManualInitialPoseUsesDataTime) {   // I3: a manual pose stamped by another clock
  Rig r; double t = r.bootPublish();
  ASSERT_GE(t, 0.0);
  r.d->onManualInitialPose(1.0e9);         // e.g. wall clock, far ahead of the data time
  EXPECT_EQ(r.d->reason(), "manual initial pose");
  bool timed_out = false;                  // no trust: CONVERGING must still time out in data time (10 s)
  for (int k = 0; k < 120 && !timed_out; ++k) { t += 0.1; r.step(t); timed_out = r.d->reason() == "did not converge"; }
  EXPECT_TRUE(timed_out);
}

TEST(LocRefineExecution,ProposalKeepsSolveResetRef) {
  Rig r;r.d->onExecutionReset(dora_nav::source::ResetRef{"navcmd","n1",7});std::optional<Publish> p;
  ASSERT_GE(r.bootPublish(3.0,&p),0.0);ASSERT_TRUE(p->base_reset_ref);EXPECT_EQ(p->base_reset_ref->seq,7);
}
TEST(LocRefineExecution,ResetDiscardsRunningSolve) {
  Rig r;r.d->onExecutionReset(dora_nav::source::ResetRef{"navcmd","n1",7});double t=0;
  for(;t<3.0&&r.d->state()!=RelocState::RELOCALIZING;t+=.1)EXPECT_FALSE(r.step(t));
  ASSERT_EQ(r.d->state(),RelocState::RELOCALIZING);
  r.d->onExecutionReset(dora_nav::source::ResetRef{"navcmd","n1",8});EXPECT_FALSE(r.step(t));
}
