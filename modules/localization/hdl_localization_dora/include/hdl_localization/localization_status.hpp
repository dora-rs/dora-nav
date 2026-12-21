#pragma once
#include <cmath>
#include <cstdint>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>

namespace hdl_localization {
inline int64_t sampleNs(double seconds) {
  const long double ns = std::round(static_cast<long double>(seconds) * 1e9L);
  return ns >= 1 && ns < 0x1p63L ? static_cast<int64_t>(ns) : 0;
}

enum class CorrectionStatus { None, Corrected, SkippedHighFitness, NotConverged };
struct Match {
  bool converged = false;
  double fitness = std::numeric_limits<double>::infinity();
  CorrectionStatus correction = CorrectionStatus::None;
  std::string reason;

  const char* name(bool legacy = false) const {
    switch (correction) {
      case CorrectionStatus::Corrected:
        return legacy ? "CORRECTED" : "corrected";
      case CorrectionStatus::SkippedHighFitness:
        return legacy ? "SKIP_FITNESS" : "skip_fitness";
      case CorrectionStatus::NotConverged:
        return legacy ? "NOT_CONVERGED" : "not_converged";
      default:
        return legacy ? "NONE" : "none";
    }
  }
};

// Read fitness only for a usable NDT transform. PCL can return DBL_MAX for no matches.
template <class Score>
Match assessMatch(bool converged, bool finite_transform, bool empty, double limit, Score score) {
  Match m;
  m.converged = converged;
  if (!finite_transform)
    m.reason = "non_finite_pose";
  else if (empty)
    m.reason = "empty_alignment";
  else if (!converged) {
    m.correction = CorrectionStatus::NotConverged;
    m.reason = "ndt_not_converged";
  } else {
    const double value = score();
    if (!std::isfinite(value) || value < 0 || value == std::numeric_limits<double>::max()) {
      m.reason = "invalid_fitness";
    } else {
      m.fitness = value;
      if (value > limit) {
        m.correction = CorrectionStatus::SkippedHighFitness;
        m.reason = "high_fitness";
      } else
        m.correction = CorrectionStatus::Corrected;
    }
  }
  return m;
}

struct Frame {
  int64_t stamp_ns = 0;
  std::string clock = "scan";
  Match match;
  double processing_ms = 0;
};

// Main thread only, after generation and source checks.
class LocalizationStatus {
  using Json = nlohmann::json;
  uint64_t seq_ = 0, processed_ = 0, corrected_ = 0, errors_ = 0, skips_ = 0;
  uint64_t limit_;
  bool lost_ = false;

 public:
  explicit LocalizationStatus(int limit) : limit_(limit) {}
  uint64_t processed() const { return processed_; }
  Json record(const Frame& f, uint64_t generation, uint64_t overwritten, bool numeric,
              const std::string& source_error = {}, bool reset = false) {
    const auto& m = f.match;
    std::string reason = m.reason;
    std::string state, validity = "invalid";
    if (reset) {
      skips_ = 0;
      lost_ = false;
      state = "relocalizing";
      reason = "reset_accepted";
    } else {
      ++processed_;
      if (reason == "waiting_initialpose")
        state = "initializing";
      else {
        if (!numeric) ++errors_;
        if (numeric && m.correction == CorrectionStatus::Corrected) {
          ++corrected_;
          if (source_error.empty()) {
            skips_ = 0;
            lost_ = false;
            state = "converged";
            validity = "ok";
          } else
            reason = source_error;
        } else {
          if (++skips_ >= limit_ || reason == "non_finite_pose") lost_ = true;
          if (numeric && !lost_ && source_error.empty()) validity = "low_confidence";
        }
        if (state.empty()) state = lost_ ? "lost" : "degraded";
      }
    }
    Json why = reason.empty() ? Json(nullptr) : Json(reason);
    Json header = {{"frame_id", "none"},   {"stamp_ns", f.stamp_ns}, {"clock_domain", f.clock},
                   {"header_seq", ++seq_}, {"source", "hdl"},        {"validity", validity},
                   {"reason", why}};
    Json out = {{"schema", "hdl.localization_status/v1"},
                {"event", reset ? "reset" : "cloud"},
                {"generation", generation},
                {"header", header},
                {"state", state},
                {"reason", why},
                {"converged", m.converged},
                {"correction", m.name()},
                {"fitness", std::isfinite(m.fitness) ? Json(m.fitness) : Json(nullptr)},
                {"processed", processed_},
                {"corrected", corrected_},
                {"dropped", errors_ + overwritten},
                {"consecutive_skips", skips_}};
    if (!source_error.empty()) out["source_reason"] = source_error;
    if (!reset) out["processing_ms"] = f.processing_ms;
    return out;
  }
};
}  // namespace hdl_localization
