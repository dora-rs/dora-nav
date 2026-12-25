#pragma once
#include <unistd.h>

#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>

namespace astar_planner {
// Only the worker touches the filesystem. A slow disk may drop diagnostics.
class DebugWriter {
 public:
  explicit DebugWriter(const std::string& dir) : dir_(dir) {
    if (!dir.empty()) worker_ = std::thread([this] { run(); });
  }
  ~DebugWriter() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      stop_ = true;
    }
    cv_.notify_one();
    if (worker_.joinable()) worker_.join();
  }
  void write(std::string id, uint64_t seq, std::string data) {
    for (char& c : id)
      if (!std::isalnum(static_cast<unsigned char>(c))) c = '_';
    std::lock_guard<std::mutex> lock(mu_);
    if (queue_.size() < 8)
      queue_.emplace_back(id.substr(0, 64) + "-" + std::to_string(seq) + ".json", std::move(data));
    cv_.notify_one();
  }

 private:
  void run() {
    std::string folder = dir_ + "/astar-XXXXXX";
    if (!mkdtemp(folder.data())) {
      std::cerr << "cannot create debug directory\n";
      return;
    }
    for (;;) {
      std::unique_lock<std::mutex> lock(mu_);
      cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
      if (queue_.empty()) return;
      auto item = std::move(queue_.front());
      queue_.pop_front();
      lock.unlock();
      if (!(std::ofstream(folder + "/" + item.first) << item.second)) std::cerr << "debug write failed\n";
    }
  }
  std::string dir_;
  std::thread worker_;
  std::mutex mu_;
  std::condition_variable cv_;
  std::deque<std::pair<std::string, std::string>> queue_;
  bool stop_ = false;
};
}  // namespace astar_planner
