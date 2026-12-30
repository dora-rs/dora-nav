#include "ourrosbag/stats.hpp"

#include <iomanip>
#include <iostream>
#include <sstream>

namespace ourrosbag {

StatsTracker::StatsTracker() : start_time_(std::chrono::steady_clock::now()) {}

void StatsTracker::record(const std::string& msgtype, size_t byte_size, uint64_t decode_time_ns) {
  auto& st = per_type_[msgtype];
  st.count += 1;
  st.bytes += static_cast<uint64_t>(byte_size);
  st.total_decode_ns += decode_time_ns;
  total_ += 1;
}

double StatsTracker::elapsedSeconds() const {
  const auto now = std::chrono::steady_clock::now();
  const std::chrono::duration<double> diff = now - start_time_;
  return diff.count();
}

std::string StatsTracker::formatSummary() const {
  const double elapsed = elapsedSeconds();
  const double rate = elapsed > 1e-9 ? static_cast<double>(total_) / elapsed : 0.0;

  std::ostringstream os;
  os << "\n============================================================\n";
  os << "  ourrosbag session summary (C++17)\n";
  os << "============================================================\n";
  os << "  total messages : " << total_ << "\n";
  os << std::fixed << std::setprecision(2);
  os << "  elapsed time   : " << elapsed << "s\n";
  os << std::setprecision(1);
  os << "  throughput     : " << rate << " msg/sec\n\n";

  for (const auto& [msgtype, st] : per_type_) {
    const size_t slash = msgtype.rfind('/');
    const std::string short_name = (slash == std::string::npos) ? msgtype : msgtype.substr(slash + 1);
    const double mb = static_cast<double>(st.bytes) / 1e6;
    os << "  [" << short_name << "]\n";
    os << "    messages     : " << st.count << "\n";
    os << std::setprecision(2);
    os << "    data         : " << mb << " MB\n";
    os << "    avg parse    : " << st.avgDecodeUs() << " us\n";
  }
  os << "============================================================\n";
  return os.str();
}

void StatsTracker::printSummary() const {
  std::cout << formatSummary();
}

}  // namespace ourrosbag
