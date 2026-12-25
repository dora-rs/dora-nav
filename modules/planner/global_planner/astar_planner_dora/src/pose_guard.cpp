#include "pose_guard.h"

#include <cmath>

namespace astar_planner {
namespace src = dora_nav::source;
namespace {
void check(bool ok, const char* reason) {
  if (!ok) throw std::invalid_argument(reason);
}
double scalar(const Json& j, const char* key) {
  const auto& v = j.at(key);
  check(v.is_number() && std::abs(v.get<double>()) <= 2e6, key);
  return v.get<double>();
}
uint64_t sequence(const Json& h, const char* key) {
  check(h.at(key).is_number_unsigned(), key);
  return h.at(key).get<uint64_t>();
}
}  // namespace

bool PoseSample::fresh() const { return deadline == UINT64_MAX || src::clock_ns(CLOCK_MONOTONIC) < deadline; }

PoseGuard::PoseGuard(const Json& config) {
  if (config.is_null()) return;
  src::fields(config, {"source_id", "simulated", "policy", "reset_ref"});
  source_ = src::id(config.at("source_id"));
  policy_ = src::parse_policy(config.at("policy"), src::kernel_id("/proc/sys/kernel/random/boot_id"),
                              src::boolean(config.at("simulated")));
  check(policy_.bindings.count(source_), "unbound pose_source");
  src::accept_reset(policy_.reset_ref, src::parse_reset_ref(config.at("reset_ref")), policy_);
  inputs_.emplace(policy_);
}

void PoseGuard::bind(src::SourcePolicy policy, std::string producer, std::string revision,
                     std::string reset_source) {
  check(!inputs_ && policy.bindings.count(producer) && policy.bindings.count(reset_source),
        "missing or conflicting pose binding");
  source_ = std::move(producer);
  revision_ = std::move(revision);
  reset_source_ = std::move(reset_source);
  policy_ = std::move(policy);
  inputs_.emplace(policy_);
}

bool PoseGuard::reset(const char* data, size_t size) {
  if (!runtime()) return false;
  try {
    check(data && size, "empty reset");
    auto j = src::parse_json_strict(std::string_view(data, size));
    auto ref = src::parse_reset_ref(j.at("reset_ref"));
    check(ref.source_id == reset_source_ && ref.seq && j.at("header").at("frame_id") == "map" &&
              src::finite_pose(j), "invalid localization reset");
    if (!src::accept_reset(policy_.reset_ref, ref, policy_)) return false;
    reset_ready_ = true;
    inputs_->clear();  // Keep tracker sequence and terminal conflicts across resets.
    return true;
  } catch (...) {
    reset_ready_ = false;
    throw;
  }
}

std::optional<PoseSample> PoseGuard::read(const char* data, size_t size, bool paired) {
  check(data && size, "empty pose");
  std::string_view wire(data, size);
  bool observed = false;
  try {
    return decode(src::parse_json_strict(wire), paired, observed);
  } catch (...) {
    // reject() synthesizes an invalid observation. Never feed it the
    // same sequence twice: the tracker treats conflicting reuse as terminal.
    if (inputs_) {
      if (observed)
        inputs_->clear("pose");
      else
        inputs_->reject("pose", wire);
    }
    throw;
  }
}

std::optional<PoseSample> PoseGuard::decode(const Json& j, bool paired, bool& observed) {
  check(j.is_object(), "pose object");
  PoseSample sample;
  auto& h = sample.header;
  h = j.value("header", Json::object());
  check(h.is_object(), "pose header");
  // Basis ordering is independent of an optional HDL pairing key.
  if (inputs_) {
    auto b = src::parse_basis(j.at("basis"));
    auto decision = inputs_->observe("pose", b, j.dump());
    observed = true;
    if (decision == src::ObservationDecision::duplicate) return {};
    check(decision == src::ObservationDecision::accepted && b.source_id == source_ &&
              (!runtime() || (reset_ready_ && b.config_revision == revision_)) &&
              src::valid_at(b, policy_, src::clock_ns(CLOCK_MONOTONIC)),
          "unusable pose source");
    check(j.at("frame") == "map" && j.at("source_id") == b.source_id && src::boolean(j.at("valid")) == b.valid &&
              src::boolean(j.at("simulated")) == b.simulated &&
              j.at("source_timestamp") == src::encode_time(*b.source_timestamp),
          "pose basis mirrors");
    check(src::finite_pose(j), "source pose geometry");
    sample.deadline = *src::valid_until(b, policy_);
  }
  if (h.contains("header_seq") || paired) {
    sample.key =
        PoseKey{paired || h.contains("generation") ? sequence(h, "generation") : 0, sequence(h, "header_seq")};
  } else if (!inputs_ && h.contains("seq")) {
    sample.key = PoseKey{0, sequence(h, "seq")};
  }
  if (sample.key) {
    if (high_ && *sample.key < *high_) return {};
    auto wire = j.dump();
    if (high_ && *sample.key == *high_) {
      if (last_wire_ == wire) return {};
      throw std::invalid_argument("conflicting pose sequence");
    }
    high_ = sample.key;
    last_wire_ = std::move(wire);
  } else if (high_ && j.contains("pose"))
    throw std::invalid_argument("missing pose sequence");
  if (!inputs_) {
    check(!j.contains("basis") && !j.contains("source_id") && !j.contains("source_timestamp") &&
              !j.contains("simulated"),
          "pose_source binding required");
  }
  check(!j.contains("valid") || src::boolean(j.at("valid")), "invalid pose");
  check(h.value("validity", "ok") == "ok" && j.value("status", "CORRECTED") == "CORRECTED", "pose validity");
  check(j.value("frame", "map") == "map" && j.value("frame_id", "map") == "map" &&
            h.value("frame_id", "map") == "map",
        "pose frame");
  if (h.contains("timestamp")) check(h.at("timestamp").is_number(), "timestamp");
  if (h.contains("stamp_ns")) sequence(h, "stamp_ns");
  if (h.contains("clock_domain")) check(h.at("clock_domain").is_string(), "clock_domain");
  auto& p = j.at("pose").at("position");
  auto& q = j.at("pose").at("orientation");
  if (p.contains("z")) scalar(p, "z");
  double x = scalar(q, "x"), y = scalar(q, "y"), z = scalar(q, "z"), w = scalar(q, "w");
  double n = x * x + y * y + z * z + w * w;
  check(n > 1e-12, "quaternion");
  sample.pose = {scalar(p, "x"), scalar(p, "y"), std::atan2(2 * (w * z + x * y), n - 2 * (y * y + z * z))};
  for (auto item : {std::make_pair("x", sample.pose.x), std::make_pair("y", sample.pose.y),
                    std::make_pair("yaw", sample.pose.yaw)})
    if (j.contains(item.first)) check(std::abs(scalar(j, item.first) - item.second) <= 1e-9, "flat pose mismatch");
  return sample;
}
}  // namespace astar_planner
