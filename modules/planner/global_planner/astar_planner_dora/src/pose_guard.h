#pragma once

#include "dora_nav/source_inputs.hpp"
#include "pose2d.h"

namespace astar_planner {
using Json = nlohmann::json;
using PoseKey = std::pair<uint64_t, uint64_t>;

struct PoseSample {
  nav_costmap::Pose2D pose;
  Json header;
  std::optional<PoseKey> key;
  uint64_t deadline = UINT64_MAX;
  bool fresh() const;
};

// Keep stream identity and high-water marks even when the usable sample is erased.
class PoseGuard {
 public:
  explicit PoseGuard(const Json& config);
  void bind(dora_nav::source::SourcePolicy policy, std::string producer, std::string revision,
            std::string reset_source);
  bool runtime() const { return !reset_source_.empty(); }
  bool reset(const char* data, size_t size);
  std::optional<PoseSample> read(const char* data, size_t size, bool paired);

 private:
  std::optional<PoseSample> decode(const Json& value, bool paired, bool& observed);
  std::optional<PoseKey> high_;
  std::string last_wire_;
  std::string source_, revision_, reset_source_;
  bool reset_ready_ = false;
  dora_nav::source::SourcePolicy policy_;
  std::optional<dora_nav::source::SourceInputs> inputs_;
};
}  // namespace astar_planner
