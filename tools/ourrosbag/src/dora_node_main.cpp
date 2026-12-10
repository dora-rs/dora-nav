#include "ourrosbag/bag_reader.hpp"
#include "ourrosbag/config.hpp"
#include "ourrosbag/msg_decoder.hpp"
#include "ourrosbag/player.hpp"
#include "ourrosbag/wire_serializer.hpp"

#include <atomic>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

extern "C" {
#include "node_api.h"
}

int main(int argc, char** argv) {
  std::string config_path = "configs/default.yml";
  if (argc >= 2 && argv[1] && argv[1][0] != '\0') {
    config_path = argv[1];
  } else if (const char* env_cfg = std::getenv("OURROSBAG_CONFIG")) {
    if (*env_cfg) config_path = env_cfg;
  }

  ourrosbag::BagConfig config;
  try {
    config = ourrosbag::loadConfig(config_path);
    if (const char* env_bag = std::getenv("OURROSBAG_BAG_PATH")) {
      if (*env_bag) config.bag_path = env_bag;
    }
    if (const char* env_fmt = std::getenv("POINT_CLOUD_FORMAT")) {
      if (*env_fmt) config.output.pointcloud_format = ourrosbag::parsePointCloudWireFormat(env_fmt);
    }
  } catch (const std::exception& e) {
    std::cerr << "[ourrosbag_dora] Bad config '" << config_path << "': " << e.what() << "\n";
    return 2;
  }

  void* ctx = init_dora_context_from_env();
  if (!ctx) {
    std::cerr << "[ourrosbag_dora] Failed to initialize Dora context from env\n";
    return 1;
  }

  try {
    ourrosbag::BagReader reader(config);
    ourrosbag::MessageDecoder decoder;
    ourrosbag::WireSerializer serializer(config.output);
    ourrosbag::Player player(config);

    std::mutex dora_send_mu;
    std::atomic<bool> playback_finished{false};

    std::thread playback_thread([&]() {
      player.run(reader, decoder, [&](const ourrosbag::ParsedMessage& msg) -> bool {
        if (player.isStopped()) return false;
        const auto packet = serializer.serialize(msg);
        if (packet.output_id == "unknown") return true;

        std::lock_guard<std::mutex> lk(dora_send_mu);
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
      });
      playback_finished.store(true);
    });

    while (true) {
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
      if (playback_finished.load()) break;
    }

    player.stop();
    if (playback_thread.joinable()) playback_thread.join();
    decoder.stats().printSummary();
  } catch (const std::exception& e) {
    std::cerr << "[ourrosbag_dora] Runtime error: " << e.what() << "\n";
    free_dora_context(ctx);
    return 1;
  }

  free_dora_context(ctx);
  return 0;
}
