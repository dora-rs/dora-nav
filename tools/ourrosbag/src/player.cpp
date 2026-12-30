#include "ourrosbag/player.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace ourrosbag {

namespace {

double currentWallClockSec() {
  const auto now = std::chrono::system_clock::now();
  return std::chrono::duration<double>(now.time_since_epoch()).count();
}

double extractHeaderStampSec(const ParsedMessage& msg) {
  double s = 0.0;
  std::visit([&](const auto& item) {
    using T = std::decay_t<decltype(item)>;
    if constexpr (!std::is_same_v<T, UnknownMsg>) {
      s = item.header.stamp_sec;
    }
  }, msg.payload);
  return s;
}

}  // namespace

Player::Player(const BagConfig& config)
    : speed_(config.playback.speed > 0.0 ? config.playback.speed : 1.0),
      loop_(config.playback.loop),
      start_time_(config.playback.start_time),
      end_time_(config.playback.end_time),
      timestamp_mode_(config.playback.timestamp_mode) {}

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
  const double anchor_epoch_sec =
      fixed_epoch_for_test_.has_value() ? *fixed_epoch_for_test_ : currentWallClockSec();
  double loop_span_sec = 0.0;
  size_t total = 0;

  while (!isStopped()) {
    total += playOnce(reader, decoder, on_message, anchor_epoch_sec, loop_span_sec);
    if (!loop_ || isStopped()) break;
    std::cout << "[Player] Looping...\n";
  }
  return total;
}

size_t Player::playOnce(const BagReader& reader,
                        MessageDecoder& decoder,
                        const ParsedCallback& on_message,
                        double anchor_epoch_sec,
                        double& loop_span_sec) {
  bool clock_synced = false;
  std::chrono::steady_clock::time_point wall_start;
  double bag_start_sec = 0.0;
  double last_bag_elapsed = 0.0;
  double last_positive_dt = 0.001;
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

    const double bag_elapsed = std::max(0.0, bag_ts_sec - bag_start_sec);
    if (bag_elapsed > last_bag_elapsed) {
      last_positive_dt = bag_elapsed - last_bag_elapsed;
    }
    last_bag_elapsed = bag_elapsed;

    if (!disable_sleep_for_test_) {
      double pause_offset = 0.0;
      {
        std::lock_guard<std::mutex> lk(mu_);
        pause_offset = pause_total_sec_;
      }
      const double wall_elapsed =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count() - pause_offset;
      const double sleep_sec = (bag_elapsed / speed_) - wall_elapsed;
      if (sleep_sec > 0.0) {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait_for(lk, std::chrono::duration<double>(sleep_sec), [this]() { return stopped_; });
        if (stopped_) return false;
      }
    }

    ParsedMessage parsed = decoder.decode(raw);
    switch (timestamp_mode_) {
      case TimestampMode::BAG: {
        const double hdr_s = extractHeaderStampSec(parsed);
        parsed.output_timestamp_sec = (hdr_s > 0.0 && std::isfinite(hdr_s)) ? hdr_s : bag_ts_sec;
        break;
      }
      case TimestampMode::SHIFTED: {
        parsed.output_timestamp_sec = anchor_epoch_sec + loop_span_sec + bag_elapsed;
        break;
      }
      case TimestampMode::REALTIME: {
        parsed.output_timestamp_sec = currentWallClockSec();
        break;
      }
    }

    ++published;
    return on_message(parsed);
  });

  if (clock_synced) {
    loop_span_sec += last_bag_elapsed + last_positive_dt;
  }
  return published;
}

}  // namespace ourrosbag
