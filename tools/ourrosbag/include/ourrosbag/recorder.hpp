#pragma once

#include "ourrosbag/types.hpp"
#include "ourrosbag/wire_serializer.hpp"

#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <string>

namespace ourrosbag {

// Offline session recorder: writes per-topic JSONL/binary files and session_summary.json.
class Recorder {
 public:
  explicit Recorder(const std::string& output_dir);
  ~Recorder();

  void record(const ParsedMessage& msg, const WirePacket& packet);
  void close();

  uint64_t totalRecorded() const { return count_; }
  const std::string& outputDir() const { return dir_; }

 private:
  std::ofstream& writerFor(const std::string& output_id, bool is_binary);

  std::string dir_;
  std::map<std::string, std::unique_ptr<std::ofstream>> files_;
  std::map<std::string, uint64_t> per_output_counts_;
  uint64_t count_ = 0;
  bool closed_ = false;
};

}  // namespace ourrosbag
