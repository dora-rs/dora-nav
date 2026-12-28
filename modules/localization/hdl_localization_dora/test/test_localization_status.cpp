#include <gtest/gtest.h>

#include <future>
#include <hdl_localization/delivery.hpp>
#include <hdl_localization/pose_check.hpp>

namespace {
using namespace hdl_localization;
using namespace hdl_execution;
using Json = nlohmann::json;

Match match(double value = 2., bool converged = true) {
  return assessMatch(converged, true, false, 2., [=] { return value; });
}

OwnedResult frame(Match m = match()) {
  OwnedResult r;
  r.frame = Frame{sampleNs(1.2), "scan", m};
  r.port = "pose";
  r.pose = {{"header", {{"timestamp", 1.25}, {"seq", 0}, {"frame_id", "map"}}},
            {"pose",
             {{"position", {{"x", 0.}, {"y", 0.}, {"z", 0.}}},
              {"orientation", {{"w", 1.}, {"x", 0.}, {"y", 0.}, {"z", 0.}}}}},
            {"status", m.name(true)}};
  return r;
}
struct Wire {
  std::map<std::string, Json> values;
  std::string fail;
  void operator()(std::string port, const std::string& bytes) {
    EXPECT_TRUE(values.emplace(port, Json::parse(bytes.begin(), bytes.end())).second);
    if (port == fail) ++errors;
  }
  int errors = 0;
};
TEST(LocalizationStatus, SixFrames) {
  LocalizationStatus t(3);
  int n = 0;
  for (auto m : {match(), match(2.1), match(0, false), match(0, false), match(.4), match(.4)}) {
    auto r = frame(m);
    if (n == 4) r.pose["pose"]["position"]["x"] = NAN;
    Wire w;
    auto s = deliver(r, t, 0, true, "aligned", std::ref(w));
    EXPECT_EQ(s, w.values.at("status"));
    EXPECT_EQ(s["state"],
              Json::array({"converged", "degraded", "degraded", "lost", "lost", "converged"})[n].get<Json>());
    EXPECT_EQ(s["reason"], Json::array({nullptr, "high_fitness", "ndt_not_converged", "ndt_not_converged",
                                        "non_finite_pose", nullptr})[n]
                               .get<Json>());
    EXPECT_EQ(
        s["header"]["validity"],
        Json::array({"ok", "low_confidence", "low_confidence", "invalid", "invalid", "ok"})[n].get<Json>());
    EXPECT_EQ(s["converged"], n != 2 && n != 3);
    EXPECT_EQ(s["fitness"].is_null(), n == 2 || n == 3);
    EXPECT_EQ(s["correction"], Json::array({"corrected", "skip_fitness", "not_converged", "not_converged",
                                            "corrected", "corrected"})[n]
                                   .get<Json>());
    EXPECT_EQ(s["processed"], n + 1);
    EXPECT_EQ(s["corrected"], n == 5 ? 2 : 1);
    EXPECT_EQ(s["dropped"], n >= 4 ? 1 : 0);
    EXPECT_EQ(s["consecutive_skips"], n == 5 ? 0 : n);
    EXPECT_EQ(w.values.count("pose"), n == 4 ? 0 : 1);
    ++n;
  }
}
TEST(LocalizationStatus, InvalidTransformsAndQuaternions) {
  for (double bad : {NAN, INFINITY, -INFINITY}) {
    for (int col : {0, 3}) {
      Eigen::Matrix4f a = Eigen::Matrix4f::Identity();
      a(0, col) = bad;
      EXPECT_FALSE(validTransform(a));
      const Eigen::Matrix4f identity = Eigen::Matrix4f::Identity();
      EXPECT_FALSE(checkedBase(true, identity, a));
      EXPECT_FALSE(checkedBase(true, a, identity));
      EXPECT_FALSE(checkedBase(false, identity, identity));
      auto m = assessMatch(true, validTransform(a), false, 2., [] {
        ADD_FAILURE();
        return 0.;
      });
      EXPECT_EQ(m.correction, CorrectionStatus::None);
      auto r = frame(m);
      r.aligned = "{}";
      LocalizationStatus t(1);
      Wire w;
      deliver(r, t, 0, true, "aligned", std::ref(w));
      ASSERT_EQ(w.values.size(), 1u);
      EXPECT_EQ(w.values.at("status")["reason"], "non_finite_pose");
    }
  }
  for (double bad : {double(NAN), double(INFINITY), double(-INFINITY), 0.}) {
    EXPECT_FALSE(validQuaternion(Eigen::Quaternionf(bad, 0, 0, 0)));
    auto r = frame();
    r.pose["pose"]["orientation"]["w"] = bad;
    r.basis.emplace();
    r.aligned = "{}";
    LocalizationStatus t(5);
    Wire w;
    deliver(r, t, 1, true, "aligned", std::ref(w));
    EXPECT_EQ(w.values.at("pose")["status"], "INVALID");
    EXPECT_FALSE(w.values.at("pose").contains("pose"));
    EXPECT_EQ(w.values.size(), 2u);
    auto s = w.values.at("status");
    EXPECT_EQ(s["state"], "lost");
    EXPECT_EQ(s["dropped"], 2);
    EXPECT_EQ(s["corrected"], 0);
    EXPECT_EQ(s["reason"], "non_finite_pose");
  }
}
TEST(LocalizationStatus, OverflowAfterExtrinsicsAndRecovery) {
  Eigen::Matrix4f a = Eigen::Matrix4f::Identity();
  a(2, 3) = std::numeric_limits<float>::max();
  ASSERT_TRUE(validTransform(a));
  auto r = frame();
  if (!checkedBase(true, a, a)) r.frame->match.reason = "non_finite_pose";
  r.aligned = "[]";
  LocalizationStatus t(3);
  Wire w;
  auto s = deliver(r, t, 0, true, "aligned", std::ref(w));
  EXPECT_EQ(s["correction"], "corrected");
  EXPECT_EQ(s["reason"], "non_finite_pose");
  EXPECT_EQ(s["state"], "lost");
  EXPECT_EQ(s["dropped"], 1);
  EXPECT_EQ(w.values.size(), 1u);
  r = frame(match(2.1));
  w.values.clear();
  s = deliver(r, t, 0, true, "aligned", std::ref(w));
  EXPECT_EQ(s["state"], "lost");
  r = frame();
  w.values.clear();
  s = deliver(r, t, 0, true, "aligned", std::ref(w));
  EXPECT_EQ(s["state"], "converged");
  EXPECT_EQ(s["corrected"], 1);
}

TEST(LocalizationStatus, EmptyInvalidWaitAndReset) {
  LocalizationStatus t(2);
  Frame f{42};
  f.match.reason = "waiting_initialpose";
  auto s = t.record(f, 0, 0, false);
  EXPECT_EQ(s["state"], "initializing");
  EXPECT_EQ(s["dropped"], 0);
  EXPECT_EQ(s["consecutive_skips"], 0);
  f.match.reason = "empty_filtered_cloud";
  s = t.record(f, 0, 0, false);
  EXPECT_EQ(s["state"], "degraded");
  f.match = assessMatch(true, true, true, 2., [] {
    ADD_FAILURE();
    return 0.;
  });
  s = t.record(f, 0, 0, false);
  EXPECT_EQ(s["state"], "lost");
  EXPECT_EQ(s["reason"], "empty_alignment");
  EXPECT_EQ(s["dropped"], 2);
  for (double bad : {double(NAN), double(INFINITY), -1., std::numeric_limits<double>::max()}) {
    f.match = match(bad);
    s = t.record(f, 0, 0, true);
    EXPECT_EQ(s["fitness"], nullptr);
    EXPECT_EQ(s["correction"], "none");
    EXPECT_EQ(s["reason"], "invalid_fitness");
    EXPECT_EQ(s["state"], "lost");
  }
  f.match = match();
  s = t.record(f, 0, 0, true, "stale_or_no_tick");
  EXPECT_EQ(s["state"], "lost");
  EXPECT_EQ(s["header"]["validity"], "invalid");
  for (int g : {1, 2}) {
    s = t.record(Frame{99, "reset_message"}, g, 0, false, {}, true);
    EXPECT_EQ(s["generation"], g);
    EXPECT_EQ(s["processed"], 8);
    EXPECT_EQ(s["consecutive_skips"], 0);
    EXPECT_EQ(s["state"], "relocalizing");
    EXPECT_EQ(s["fitness"], nullptr);
  }
  EXPECT_EQ(t.record(f, 2, 0, true)["state"].get<std::string>(), "converged");
}
TEST(LocalizationStatus, HeaderLegacyAndSeparateFailures) {
  for (bool enabled : {false, true})
    for (auto fail : {"pose", "status"}) {
      LocalizationStatus t(1);
      auto r = frame(match(2.01));
      r.aligned = "[]";
      Wire w;
      w.fail = fail;
      deliver(r, t, 0, enabled, "aligned", std::ref(w));
      EXPECT_EQ(w.errors, enabled || w.fail == "pose" ? 1 : 0);
      EXPECT_EQ(w.values.count("aligned"), 1u);
      EXPECT_EQ(w.values.count("status"), enabled ? 1u : 0u);
      auto h = w.values.at("pose")["header"];
      EXPECT_EQ(h["timestamp"], 1.25);
      EXPECT_EQ(h.contains("validity"), enabled);
      EXPECT_EQ(h["frame_id"], "map");
      if (enabled) {
        auto s = w.values.at("status");
        EXPECT_EQ(s["state"], "lost");
        EXPECT_TRUE(s["converged"].is_boolean());
        EXPECT_TRUE(s["fitness"].is_number_float());
        EXPECT_TRUE(s["processed"].is_number_unsigned());
        EXPECT_EQ(h["header_seq"], s["header"]["header_seq"]);
        EXPECT_EQ(h["clock_domain"], "scan");
        EXPECT_EQ(h["stamp_ns"], 1200000000);
      }
    }
}
TEST(LocalizationStatus, BackpressureFenceAndStop) {
  for (int action = 0; action < 3; ++action) {
    HdlOutputQueue q(1);
    ASSERT_TRUE(q.submit(frame()));
    std::promise<void> started;
    auto worker = std::async(std::launch::async, [&] {
      started.set_value();
      return q.submit(frame());
    });
    started.get_future().wait();
    EXPECT_EQ(worker.wait_for(std::chrono::milliseconds(2)), std::future_status::timeout);
    if (action == 0) EXPECT_EQ(q.drain().size(), 1u);
    if (action == 1) EXPECT_EQ(q.fence(1), 1u);
    if (action == 2) q.stop();
    EXPECT_EQ(worker.get(), action == 0);
    EXPECT_EQ(q.drain().size(), action == 0 ? 1u : 0u);
    EXPECT_EQ(q.dropped(), 0u);
  }
}
}  // namespace
