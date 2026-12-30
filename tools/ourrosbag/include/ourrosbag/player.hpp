#pragma once

#include "ourrosbag/bag_reader.hpp"
#include "ourrosbag/config.hpp"
#include "ourrosbag/msg_decoder.hpp"
#include "ourrosbag/types.hpp"

#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>

namespace ourrosbag {

using ParsedCallback = std::function<bool(const ParsedMessage&)>;

class Player {
 public:
  explicit Player(const BagConfig& config);

  bool isPaused() const;
  bool isStopped() const;
  TimestampMode timestampMode() const { return timestamp_mode_; }

  void pause();
  void resume();
  void togglePause();
  void stop();

  // Runs playback (single pass or looped according to config.playback). Returns total published count.
  size_t run(const BagReader& reader, MessageDecoder& decoder, const ParsedCallback& on_message);

  // Exposed for --no-sleep benchmarking and deterministic unit tests.
  void setSleepDisabledForTest(bool disabled) { disable_sleep_for_test_ = disabled; }
  void setBaseEpochForTest(double epoch_sec) { fixed_epoch_for_test_ = epoch_sec; }

 private:
  size_t playOnce(const BagReader& reader,
                  MessageDecoder& decoder,
                  const ParsedCallback& on_message,
                  double anchor_epoch_sec,
                  double& loop_span_sec);
  void waitWhilePaused();

  double speed_ = 1.0;
  bool loop_ = false;
  double start_time_ = 0.0;
  std::optional<double> end_time_;
  TimestampMode timestamp_mode_ = TimestampMode::SHIFTED;
  bool disable_sleep_for_test_ = false;
  std::optional<double> fixed_epoch_for_test_;

  mutable std::mutex mu_;
  std::condition_variable cv_;
  bool paused_ = false;
  bool stopped_ = false;
  std::chrono::steady_clock::time_point pause_start_;
  double pause_total_sec_ = 0.0;
};

}  // namespace ourrosbag
