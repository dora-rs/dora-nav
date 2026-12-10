#pragma once

#include "ourrosbag/bag_reader.hpp"
#include "ourrosbag/config.hpp"
#include "ourrosbag/msg_decoder.hpp"
#include "ourrosbag/types.hpp"

#include <atomic>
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

  void pause();
  void resume();
  void togglePause();
  void stop();

  // Runs playback (single pass or looped according to config.playback). Returns total published count.
  size_t run(const BagReader& reader, MessageDecoder& decoder, const ParsedCallback& on_message);

  // Exposed for deterministic timing tests without sleeping wall time.
  void setSleepDisabledForTest(bool disabled) { disable_sleep_for_test_ = disabled; }

 private:
  size_t playOnce(const BagReader& reader, MessageDecoder& decoder, const ParsedCallback& on_message);
  void waitWhilePaused();

  double speed_ = 1.0;
  bool loop_ = false;
  double start_time_ = 0.0;
  std::optional<double> end_time_;
  bool disable_sleep_for_test_ = false;

  mutable std::mutex mu_;
  std::condition_variable cv_;
  bool paused_ = false;
  bool stopped_ = false;
  std::chrono::steady_clock::time_point pause_start_;
  double pause_total_sec_ = 0.0;
};

}  // namespace ourrosbag
