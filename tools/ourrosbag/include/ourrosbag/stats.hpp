#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace ourrosbag {

struct TypeStats {
  uint64_t count = 0;
  uint64_t bytes = 0;
  uint64_t total_decode_ns = 0;

  double avgDecodeUs() const {
    return count > 0 ? (static_cast<double>(total_decode_ns) / static_cast<double>(count)) / 1000.0 : 0.0;
  }
};

class StatsTracker {
 public:
  StatsTracker();

  void record(const std::string& msgtype, size_t byte_size, uint64_t decode_time_ns);

  uint64_t totalMessages() const { return total_; }
  const std::map<std::string, TypeStats>& perType() const { return per_type_; }
  double elapsedSeconds() const;
  std::string formatSummary() const;
  void printSummary() const;

 private:
  std::chrono::steady_clock::time_point start_time_;
  std::map<std::string, TypeStats> per_type_;
  uint64_t total_ = 0;
};

}  // namespace ourrosbag
