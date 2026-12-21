#pragma once
#include <dora_nav/source_derive.hpp>
#include <output_queue.hpp>

namespace hdl_execution {
// Main thread only. Each send reports its own failure, so status remains observable
// even when a subscriber or port is unavailable.
template <class Send>
auto deliver(OwnedResult& result, hdl_localization::LocalizationStatus& tracker, uint64_t overwritten,
             bool enabled, const std::string& aligned_port, Send send) {
  using namespace dora_nav::source;
  auto& pose = result.pose;
  auto& frame = result.frame.value();
  if (!pose.is_null() && !finite_pose(pose)) frame.match.reason = "non_finite_pose";
  if (frame.match.reason == "non_finite_pose") pose = nullptr;
  const bool numeric = !pose.is_null();
  std::string error;
  if (result.basis) {
    auto& basis = *result.basis;
    if (!numeric) {
      pose = {{"status", "INVALID"}};
      basis.valid = false;
      if (basis.reason.empty()) basis.reason = frame.match.reason;
    }
    if (!basis.valid) error = basis.reason.empty() ? "invalid_source" : basis.reason;
    pose["frame"] = "map";
    attach_basis(pose, basis);
  }
  auto status = tracker.record(frame, result.generation, overwritten, numeric, error);
  if (enabled) {
    if (numeric) {
      auto& header = pose["header"];
      header.update(status.at("header"));
      header["frame_id"] = "map";
      header["generation"] = result.generation;
    }
    send("status", status.dump());
  }
  if (!pose.is_null()) send(result.port, pose.dump());
  if (numeric && !result.aligned.empty()) send(aligned_port, result.aligned);
  return status;
}
}  // namespace hdl_execution
