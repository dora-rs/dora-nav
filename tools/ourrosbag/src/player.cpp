#include "ourrosbag/player.hpp"

#include <iostream>
#include <thread>

namespace ourrosbag {

Player::Player(const BagConfig& config)
    : speed_(config.playback.speed > 0.0 ? config.playback.speed : 1.0),
      loop_(config.playback.loop),
      start_time_(config.playback.start_time),
      end_time_(config.playback.end_time) {}

bool Player::isPaused() const {
  std::lock_guard<std::mutex> lk(mu_);
  return paused_;
}

bool Player::isStopped() const {
  std::lock_guard<std::mutex> lk(mu_);
  return stopped_;
}

void Player::pause() {
  std::lock_guard<std::mutex> lk(mu_);
  if (!paused_) {
    paused_ = true;
    pause_start_ = std::chrono::steady_clock::now();
    std::cout << "[Player] Paused. Press 'p' to resume.\n";
  }
}

void Player::resume() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (paused_) {
      const auto now = std::chrono::steady_clock::now();
      const std::chrono::duration<double> diff = now - pause_start_;
      pause_total_sec_ += diff.count();
      paused_ = false;
      std::cout << "[Player] Resumed.\n";
    }
  }
  cv_.notify_all();
}

void Player::togglePause() {
  bool should_resume = false;
  {
    std::lock_guard<std::mutex> lk(mu_);
    should_resume = paused_;
  }
  if (should_resume) resume();
  else pause();
}

void Player::stop() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    stopped_ = true;
    paused_ = false;
  }
  cv_.notify_all();
}

void Player::waitWhilePaused() {
  std::unique_lock<std::mutex> lk(mu_);
  cv_.wait(lk, [this]() { return !paused_ || stopped_; });
}

size_t Player::run(const BagReader& reader, MessageDecoder& decoder, const ParsedCallback& on_message) {
  size_t total = 0;
  while (!isStopped()) {
    total += playOnce(reader, decoder, on_message);
    if (!loop_ || isStopped()) break;
    std::cout << "[Player] Looping...\n";
  }
  return total;
}

size_t Player::playOnce(const BagReader& reader, MessageDecoder& decoder, const ParsedCallback& on_message) {
  bool clock_synced = false;
  std::chrono::steady_clock::time_point wall_start;
  double bag_start_sec = 0.0;
  size_t published = 0;

  reader.readMessages([&](const RawMessage& raw) -> bool {
    waitWhilePaused();
    if (isStopped()) return false;

    const double bag_ts_sec = static_cast<double>(raw.timestamp_ns) * 1e-9;
    if (bag_ts_sec < start_time_) {
      return true;
    }
    if (end_time_.has_value() && bag_ts_sec > *end_time_) {
      std::cout << "[Player] Reached end_time, stopping.\n";
      return false;
    }

    if (!clock_synced) {
      wall_start = std::chrono::steady_clock::now();
      bag_start_sec = bag_ts_sec;
      {
        std::lock_guard<std::mutex> lk(mu_);
        pause_total_sec_ = 0.0;
      }
      clock_synced = true;
    }

    if (!disable_sleep_for_test_) {
      double pause_offset = 0.0;
      {
        std::lock_guard<std::mutex> lk(mu_);
        pause_offset = pause_total_sec_;
      }
      const double bag_elapsed = bag_ts_sec - bag_start_sec;
      const double wall_elapsed =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count() - pause_offset;
      const double sleep_sec = (bag_elapsed / speed_) - wall_elapsed;
      if (sleep_sec > 0.0) {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait_for(lk, std::chrono::duration<double>(sleep_sec), [this]() { return stopped_; });
        if (stopped_) return false;
      }
    }

    const ParsedMessage parsed = decoder.decode(raw);
    ++published;
    return on_message(parsed);
  });

  return published;
}

}  // namespace ourrosbag
