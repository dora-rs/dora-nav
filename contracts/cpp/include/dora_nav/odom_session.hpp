#pragma once
// Optional legacy /1 odometry-frame identity. This is independent of nav-source/1 provenance.
#include <optional>
#include <stdexcept>
#include <string>
#include <nlohmann/json.hpp>

namespace dora_nav {
class OdomSession {
 public:
  enum class Decision { accepted, changed, rejected };
  static constexpr double kRestartGapS = 0.5;
  // The default 10 Hz FAST-LIO can skip nine unmatched scans. Allow the 1 s
  // between valid outputs plus one scan of jitter only within a tagged session.
  // This governs origin continuity, never pose freshness or interpolation.
  static constexpr double kSameSessionGapS = 1.1;
  static bool timeDiscontinuity(double previous, double t, bool same_session,
                               double fallback_gap_s = kRestartGapS) {
    return t < previous || t > previous + (same_session ? kSameSessionGapS : fallback_gap_s);
  }

  static std::optional<std::string> parse(const nlohmann::json& packet) {
    if (!packet.contains("odom_session")) return {};
    const auto& value = packet.at("odom_session");
    if (!value.is_string()) throw std::invalid_argument("odom_session must be a nonempty string of at most 128 bytes");
    auto session = value.get<std::string>();
    validate(session);
    return session;
  }
  Decision observe(const std::optional<std::string>& session) {
    if (session) validate(*session);
    if (current_ && !session) return Decision::rejected;
    const bool changed = observed_ && session != current_;
    current_ = session;
    observed_ = true;
    return changed ? Decision::changed : Decision::accepted;
  }
  // Derived data may not establish or change the odometry identity. A future session's
  // transform arriving before its odometry is ignored until a fresh correction arrives.
  bool matches(const std::optional<std::string>& session) const { return session == current_; }
  const std::optional<std::string>& value() const { return current_; }
 private:
  static void validate(const std::string& session) {
    if (session.empty() || session.size() > 128) throw std::invalid_argument("odom_session must be a nonempty string of at most 128 bytes");
  }
  std::optional<std::string> current_;
  bool observed_ = false;
};
}  // namespace dora_nav
