// pose_fuser (Plan 7 M2 task 3): map->odom from map-localization poses and the odometry at the same instant,
// map->base_footprint at the odometry rate.
#include <gtest/gtest.h>

#include <cmath>

#include "pose_fuser.h"
#include "pose_json.h"

using pose_fuser::PoseFuser;

namespace {
Eigen::Isometry3d P(double x, double y, double yaw_deg) {   // planar pose
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, y, 0);
  T.linear() = Eigen::AngleAxisd(yaw_deg * M_PI / 180, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}
double yawDeg(const Eigen::Isometry3d& T) { return std::atan2(T.linear()(1, 0), T.linear()(0, 0)) * 180 / M_PI; }
void expectPose(const Eigen::Isometry3d& T, double x, double y, double yaw_deg) {
  EXPECT_NEAR(T.translation().x(), x, 1e-9); EXPECT_NEAR(T.translation().y(), y, 1e-9);
  EXPECT_NEAR(yawDeg(T), yaw_deg, 1e-7);
}
}  // namespace

TEST(PoseFuser, ComposesMapOdom) {
  PoseFuser f;
  f.onOdom(1.0, P(1, 0, 0));
  const auto o = f.onMapPose(1.0, P(3, 1, 90));
  ASSERT_TRUE(o.map_odom); expectPose(*o.map_odom, 3, 0, 90);
  const auto b = f.onOdom(1.1, P(2, 0, 0));
  ASSERT_TRUE(b.map_base); expectPose(*b.map_base, 3, 2, 90);
}

TEST(PoseFuser, InterpolatesOdomAtMapStamp) {
  PoseFuser f;
  f.onOdom(1.0, P(0, 0, 0)); f.onOdom(1.1, P(0.1, 0, 0));
  const auto o = f.onMapPose(1.05, P(5, 5, 0));
  ASSERT_TRUE(o.map_odom); expectPose(*o.map_odom, 4.95, 5, 0);
}

TEST(PoseFuser, MapPoseBeforeOdomIsHeld) {
  PoseFuser f;
  f.onOdom(1.95, P(0, 0, 0));
  EXPECT_FALSE(f.onMapPose(2.0, P(1, 1, 0)).map_odom);
  const auto o = f.onOdom(2.05, P(0, 0, 0));
  ASSERT_TRUE(o.map_odom); expectPose(*o.map_odom, 1, 1, 0);
  ASSERT_TRUE(o.map_base); expectPose(*o.map_base, 1, 1, 0);
}

TEST(PoseFuser, NoMapBaseBeforeFirstMapPose) {
  PoseFuser f;
  EXPECT_FALSE(f.onOdom(1.0, P(0, 0, 0)).map_base);
  EXPECT_FALSE(f.onOdom(1.1, P(0.1, 0, 0)).map_base);
}

TEST(PoseFuser, StaleMapPoseDropped) {
  PoseFuser f;
  for (int i = 0; i <= 50; ++i) f.onOdom(i * 0.1, P(i * 0.01, 0, 0));
  EXPECT_FALSE(f.onMapPose(2.5, P(1, 1, 0)).map_odom);   // older than the 2 s odom history
  EXPECT_FALSE(f.onOdom(5.1, P(0.51, 0, 0)).map_base);
}

TEST(PoseFuser, GapTooLargeNotInterpolated) {
  PoseFuser f;
  f.onOdom(1.0, P(0, 0, 0)); f.onOdom(1.5, P(0.5, 0, 0));
  EXPECT_FALSE(f.onMapPose(1.25, P(1, 1, 0)).map_odom);
  EXPECT_FALSE(f.onOdom(1.6, P(0.6, 0, 0)).map_base);
}

TEST(PoseFuser, OdomClockJumpResets) {
  PoseFuser f;
  f.onOdom(1.0, P(0, 0, 0));
  ASSERT_TRUE(f.onMapPose(1.0, P(1, 0, 0)).map_odom);
  ASSERT_TRUE(f.onOdom(1.1, P(0, 0, 0)).map_base);
  const auto j = f.onOdom(0.5, P(0, 0, 0));               // bag loop / Super-LIO restart
  EXPECT_TRUE(j.reset);
  EXPECT_FALSE(j.map_base);
  EXPECT_FALSE(f.onOdom(0.6, P(0, 0, 0)).map_base);
  ASSERT_TRUE(f.onMapPose(0.6, P(2, 0, 0)).map_odom);
  EXPECT_TRUE(f.onOdom(0.7, P(0, 0, 0)).map_base);
}

TEST(PoseFuserJson, UncorrectedPoseIgnored) {
  double t; Eigen::Isometry3d T; bool corrected = true;
  const std::string base = R"({"header":{"timestamp":3.5,"seq":1,"frame_id":"map"},)"
                           R"("pose":{"position":{"x":1,"y":2,"z":0},"orientation":{"w":1,"x":0,"y":0,"z":0}})";
  ASSERT_TRUE(pose_fuser::parseMapPose(base + R"(,"status":"SKIP_FITNESS","fitness":7.1})", t, T, corrected));
  EXPECT_FALSE(corrected);
  ASSERT_TRUE(pose_fuser::parseMapPose(base + R"(,"status":"CORRECTED","fitness":0.02})", t, T, corrected));
  EXPECT_TRUE(corrected);
  ASSERT_TRUE(pose_fuser::parseMapPose(base + "}", t, T, corrected));   // a pose source without status
  EXPECT_TRUE(corrected);
  EXPECT_DOUBLE_EQ(t, 3.5); EXPECT_DOUBLE_EQ(T.translation().y(), 2.0);
}

TEST(PoseFuserJson, RejectsMalformed) {
  double t; Eigen::Isometry3d T; Eigen::Vector3d lin, ang; bool corrected;
  EXPECT_FALSE(pose_fuser::parseOdom("not json", t, T, lin, ang));
  EXPECT_FALSE(pose_fuser::parseOdom(R"({"header":{"seq":1},"pose":{"position":{"x":0,"y":0,"z":0},)"
                                     R"("orientation":{"w":1,"x":0,"y":0,"z":0}}})", t, T, lin, ang));
  EXPECT_FALSE(pose_fuser::parseMapPose(R"({"header":{"timestamp":1.0}})", t, T, corrected));
}

TEST(PoseFuserJson, LegacyOdomRejectsInvalidOrMissingRequiredSession) {
  const auto wire = pose_fuser::mapBaseToJson(1, 0, P(0,0,0), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  auto packet = nlohmann::json::parse(wire);
  double t;
  Eigen::Isometry3d T;
  Eigen::Vector3d lin, ang;
  std::optional<std::string> session;
  auto parse = [&](bool require_session) {
    return pose_fuser::parseOdom(packet.dump(), t, T, lin, ang, &session, require_session);
  };
  EXPECT_TRUE(parse(false));    // An untagged producer stays compatible.
  EXPECT_FALSE(session);
  EXPECT_FALSE(parse(true));    // A tagged producer cannot silently drop its identity.
  for (const auto& invalid : nlohmann::json::array({nullptr, 7, "", std::string(129, 'x')})) {
    packet["odom_session"] = invalid;
    EXPECT_FALSE(parse(false));
  }
  packet["odom_session"] = "process-b";
  ASSERT_TRUE(parse(true));
  EXPECT_EQ(session, "process-b");
  auto duplicate = packet.dump();
  duplicate.pop_back();
  duplicate += R"(,"odom_session":"process-a"})";
  EXPECT_FALSE(pose_fuser::parseOdom(duplicate, t, T, lin, ang, &session));
}

TEST(PoseFuserJson, MapBaseRoundTrip) {
  const Eigen::Isometry3d T = P(1.5, -2.25, 33);
  const std::string s = pose_fuser::mapBaseToJson(12.25, 9, T, Eigen::Vector3d(0.2, 0.01, 0), Eigen::Vector3d(0, 0, 0.3));
  double t; Eigen::Isometry3d R; Eigen::Vector3d lin, ang;
  ASSERT_TRUE(pose_fuser::parseOdom(s, t, R, lin, ang));
  EXPECT_DOUBLE_EQ(t, 12.25);
  EXPECT_TRUE(R.isApprox(T, 1e-9));
  EXPECT_NEAR(lin.x(), 0.2, 1e-9); EXPECT_NEAR(lin.y(), 0.01, 1e-9); EXPECT_NEAR(ang.z(), 0.3, 1e-9);
  EXPECT_NE(s.find("\"child_frame_id\":\"base_footprint\""), std::string::npos);
  EXPECT_NE(pose_fuser::mapOdomToJson(1.0, 2, T).find("\"child_frame_id\":\"odom\""), std::string::npos);
}

TEST(PoseFuser, OdomGapResets) {                    // final review I1: Super-LIO crash-restart on a monotonic clock
  PoseFuser f;
  f.onOdom(10.0, P(5, 0, 0));
  ASSERT_TRUE(f.onMapPose(10.0, P(5, 0, 0)).map_odom);
  ASSERT_TRUE(f.onOdom(10.1, P(5.01, 0, 0)).map_base);
  const auto r = f.onOdom(11.2, P(0, 0, 0));          // new process: odom restarts at its origin after >= 0.8 s init
  EXPECT_TRUE(r.reset);
  EXPECT_FALSE(r.map_base);                           // the old map->odom must not be applied to the new odom frame
  ASSERT_TRUE(f.onMapPose(11.2, P(5.02, 0, 0)).map_odom);
  const auto b = f.onOdom(11.3, P(0.01, 0, 0));
  ASSERT_TRUE(b.map_base); expectPose(*b.map_base, 5.03, 0, 0);
}


TEST(PoseFuser, FastSessionRestartClearsAlignmentAndPendingCorrections) {
  PoseFuser f;
  f.onOdom(10.0, P(5, 0, 0), {}, "process-a");
  ASSERT_TRUE(f.onMapPose(10.0, P(8, 0, 0)).map_odom);
  EXPECT_FALSE(f.onMapPose(10.15, P(99, 0, 0)).map_odom);  // pending old-origin correction
  const auto restarted = f.onOdom(10.1, P(0, 0, 0), {}, "process-b");
  EXPECT_TRUE(restarted.reset);
  EXPECT_FALSE(restarted.map_base);
  EXPECT_FALSE(f.onOdom(10.2, P(.1, 0, 0), {}, "process-b").map_base);
  EXPECT_FALSE(f.onMapPose(10.0, P(8, 0, 0)).map_odom); // queued pre-restart correction
  ASSERT_TRUE(f.onMapPose(10.2, P(8.1, 0, 0)).map_odom);
  const auto out = f.onOdom(10.3, P(.2, 0, 0), {}, "process-b");
  ASSERT_TRUE(out.map_base); expectPose(*out.map_base, 8.2, 0, 0);
}

TEST(PoseFuser, TaggedSessionCannotBeBypassedByUntaggedOdom) {
  PoseFuser f;
  f.onOdom(1, P(0,0,0), {}, "process-a");
  ASSERT_TRUE(f.onMapPose(1, P(5,0,0)).map_odom);
  EXPECT_FALSE(f.onOdom(1.1, P(100,0,0)).map_base);
  const auto out=f.onOdom(1.2, P(.2,0,0), {}, "process-a");
  ASSERT_TRUE(out.map_base); expectPose(*out.map_base,5.2,0,0);
}

TEST(PoseFuserJson, SessionIsPreservedOnBothDerivedPoses) {
  auto mo=nlohmann::json::parse(pose_fuser::mapOdomToJson(1,0,P(0,0,0),"process-a"));
  auto mb=nlohmann::json::parse(pose_fuser::mapBaseToJson(1,0,P(0,0,0),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),"process-a"));
  EXPECT_EQ(mo.at("odom_session"),"process-a");EXPECT_EQ(mb.at("odom_session"),"process-a");
  EXPECT_FALSE(nlohmann::json::parse(pose_fuser::mapOdomToJson(1,0,P(0,0,0))).contains("odom_session"));
}

TEST(PoseFuser, SameSessionDropoutPreservesAlignmentWithoutInterpolatingAcrossIt) {
  PoseFuser f;
  f.onOdom(0, P(0, 0, 0), {}, "a");
  ASSERT_TRUE(f.onMapPose(0, P(5, 0, 0)).map_odom);
  EXPECT_FALSE(f.onMapPose(.3, P(99, 0, 0)).map_odom);
  for (double t : {.6, 1.6, 2.65}) {
    const auto out = f.onOdom(t, P(.1, 0, 0), {}, "a");
    EXPECT_FALSE(out.reset);
    ASSERT_TRUE(out.map_base);
    expectPose(*out.map_base, 5.1, 0, 0);
  }
  EXPECT_EQ(f.dropped(), 1u);
  const auto expired = f.onOdom(4., P(0, 0, 0), {}, "a");
  EXPECT_TRUE(expired.reset);
  EXPECT_FALSE(expired.map_base);
  EXPECT_TRUE(f.onOdom(3.9, P(0, 0, 0), {}, "a").reset);
}
