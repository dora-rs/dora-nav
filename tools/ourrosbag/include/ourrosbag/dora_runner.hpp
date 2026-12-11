#pragma once

// Header-only Dora C API playback runner.
// The including translation unit must include "node_api.h" (real or mock) before this header.

#include "ourrosbag/bag_reader.hpp"
#include "ourrosbag/config.hpp"
#include "ourrosbag/msg_decoder.hpp"
#include "ourrosbag/player.hpp"
#include "ourrosbag/wire_serializer.hpp"

#include <atomic>
#include <iostream>
#include <string>
#include <thread>

namespace ourrosbag {

struct DoraRunOptions {
  bool enable_control = false;
  bool disable_sleep = false;
};

inline int runDoraPlayback(void* ctx, const BagConfig& config, const DoraRunOptions& opts = {}) {
  if (!ctx) return 1;

  BagReader reader(config);
  MessageDecoder decoder;
  WireSerializer serializer(config.output);
  Player player(config);
  if (opts.disable_sleep) {
    player.setSleepDisabledForTest(true);
  }

  WirePacket packet;
  auto emit_fn = [&](const ParsedMessage& msg) -> bool {
    if (player.isStopped()) return false;
    serializer.serializeInto(msg, packet);
    if (packet.output_id == "unknown") return true;

    const int rc = dora_send_output(
        ctx,
        packet.output_id.data(),
        packet.output_id.size(),
        reinterpret_cast<const char*>(packet.bytes.data()),
        packet.bytes.size());
    if (rc != 0) {
      std::cerr << "[ourrosbag_dora] dora_send_output failed on '" << packet.output_id << "'\n";
    }
    return !player.isStopped();
  };

  // Single-pass playback without control input: run on the caller thread and exit cleanly at EOF.
  if (!config.playback.loop && !opts.enable_control) {
    player.run(reader, decoder, emit_fn);
    decoder.stats().printSummary();
    return 0;
  }

  // Looped or control-enabled mode: stream in worker thread while handling Dora Stop / control events.
  std::atomic<bool> playback_finished{false};
  std::thread playback_thread([&]() {
    player.run(reader, decoder, emit_fn);
    playback_finished.store(true);
  });

  while (!playback_finished.load()) {
    void* ev = dora_next_event(ctx);
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) {
      free_dora_event(ev);
      player.stop();
      break;
    }
    if (ty == DoraEventType_Input) {
      char* id_ptr = nullptr;
      size_t id_len = 0;
      read_dora_input_id(ev, &id_ptr, &id_len);
      const std::string input_id(id_ptr, id_len);
      if (input_id == "control") {
        char* data_ptr = nullptr;
        size_t data_len = 0;
        read_dora_input_data(ev, &data_ptr, &data_len);
        const std::string cmd(data_ptr, data_len);
        if (cmd == "pause") player.pause();
        else if (cmd == "resume") player.resume();
        else if (cmd == "toggle") player.togglePause();
        else if (cmd == "stop") {
          player.stop();
          free_dora_event(ev);
          break;
        }
      }
    }
    free_dora_event(ev);
  }

  player.stop();
  if (playback_thread.joinable()) playback_thread.join();
  decoder.stats().printSummary();
  return 0;
}

}  // namespace ourrosbag
