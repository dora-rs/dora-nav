#include "ourrosbag/recorder.hpp"

#include <cstring>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace ourrosbag {

Recorder::Recorder(const std::string& output_dir) : dir_(output_dir) {
  fs::create_directories(dir_);
  std::cout << "[Recorder] Writing offline session to " << dir_ << "/\n";
}

Recorder::~Recorder() {
  if (!closed_) {
    close();
  }
}

std::ofstream& Recorder::writerFor(const std::string& output_id, bool is_binary) {
  auto it = files_.find(output_id);
  if (it != files_.end()) return *it->second;

  const std::string ext = is_binary ? ".bin" : ".jsonl";
  const fs::path p = fs::path(dir_) / (output_id + ext);
  auto stream = std::make_unique<std::ofstream>(p, is_binary ? (std::ios::binary | std::ios::trunc) : std::ios::trunc);
  if (!stream->is_open()) {
    throw std::runtime_error("Failed to open recording file: " + p.string());
  }
  auto& ref = *stream;
  files_[output_id] = std::move(stream);
  return ref;
}

void Recorder::record(const ParsedMessage& msg, const WirePacket& packet) {
  auto& out = writerFor(packet.output_id, packet.is_binary);
  if (packet.is_binary) {
    // Framed record: [u64 timestamp_ns][u32 payload_len][payload_bytes]
    const uint64_t ts = msg.timestamp_ns;
    const uint32_t len = static_cast<uint32_t>(packet.bytes.size());
    out.write(reinterpret_cast<const char*>(&ts), sizeof(ts));
    out.write(reinterpret_cast<const char*>(&len), sizeof(len));
    if (len > 0) {
      out.write(reinterpret_cast<const char*>(packet.bytes.data()), static_cast<std::streamsize>(len));
    }
  } else {
    out.write(reinterpret_cast<const char*>(packet.bytes.data()),
              static_cast<std::streamsize>(packet.bytes.size()));
    out.put('\n');
  }
  per_output_counts_[packet.output_id] += 1;
  count_ += 1;
}

void Recorder::close() {
  if (closed_) return;
  closed_ = true;

  for (auto& [_, f] : files_) {
    if (f && f->is_open()) {
      f->flush();
      f->close();
    }
  }

  const fs::path summary_path = fs::path(dir_) / "session.json";
  std::ofstream summary(summary_path);
  if (summary.is_open()) {
    summary << "{\n  \"total_messages\": " << count_ << ",\n  \"outputs\": {\n";
    size_t idx = 0;
    for (const auto& [name, cnt] : per_output_counts_) {
      summary << "    \"" << name << "\": " << cnt
              << (++idx < per_output_counts_.size() ? "," : "") << "\n";
    }
    summary << "  }\n}\n";
  }

  std::cout << "[Recorder] Saved " << count_ << " messages across " << files_.size()
            << " output files in " << dir_ << "/\n";
}

}  // namespace ourrosbag
