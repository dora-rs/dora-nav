#pragma once
#include <array>
#include <cstdint>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "controller_params.h"

namespace pure_pursuit {
// A single planner publishes monotonically increasing plan IDs for its lifetime.
// The four ports are independent. Only the newest attempt can authorize motion.
class PlanInbox {
  using Json = nlohmann::json;
  using Key = std::pair<uint64_t, uint64_t>;

 public:
  void receive(double t, const std::string& port, const Json& msg, const ControllerParams& cfg);
  void invalidate();
  void loseLocalization();
  bool acceptPose(const Json& header);
  void retire(const std::string& goal, const Json& execution) {
    if (goal == goal_ && execution == execution_) invalidate();
  }
  bool ready(double t, const ControllerParams& cfg, const std::string& goal, const Json& execution, double x,
             double y);
  uint64_t id() const { return id_; }
  double since() const { return since_; }
  const auto& points() const { return points_; }
  double speed(size_t index) const;
  double angularLimit() const { return omega_; }

 private:
  void localization(double t, const Json& msg);
  void decode(const Json& msg, bool timed);
  std::optional<Key> loc_, lost_, pose_;
  Key planned_at_{};
  bool healthy_ = false, rejected_ = false;
  uint64_t id_ = 0, revision_ = 0;
  double since_ = 0, loc_time_ = 0, omega_ = 0;
  std::string goal_;
  Json execution_;
  std::map<std::string, Json> parts_;
  std::vector<std::array<double, 2>> points_;
  std::vector<double> speeds_;
};
}  // namespace pure_pursuit
