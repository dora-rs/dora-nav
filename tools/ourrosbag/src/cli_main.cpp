#include "ourrosbag/bag_reader.hpp"
#include "ourrosbag/config.hpp"
#include "ourrosbag/msg_decoder.hpp"
#include "ourrosbag/player.hpp"
#include "ourrosbag/recorder.hpp"
#include "ourrosbag/wire_serializer.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#ifdef _WIN32
#include <conio.h>
#else
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace {

std::atomic<ourrosbag::Player*> g_player_for_sig{nullptr};

void handleSignal(int) {
  if (auto* p = g_player_for_sig.load()) {
    p->stop();
  }
}

void keyboardLoop(ourrosbag::Player& player, std::atomic<bool>& done) {
#ifdef _WIN32
  while (!done.load() && !player.isStopped()) {
    if (_kbhit()) {
      const int ch = _getch();
      if (ch == 'p' || ch == 'P') {
        player.togglePause();
      } else if (ch == 'q' || ch == 'Q') {
        player.stop();
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
#else
  if (!isatty(STDIN_FILENO)) return;
  termios old_t{};
  if (tcgetattr(STDIN_FILENO, &old_t) != 0) return;
  termios raw = old_t;
  raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
  tcsetattr(STDIN_FILENO, TCSANOW, &raw);
  while (!done.load() && !player.isStopped()) {
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(STDIN_FILENO, &fds);
    timeval tv{0, 50000};
    if (select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv) > 0) {
      char ch = 0;
      if (read(STDIN_FILENO, &ch, 1) == 1) {
        if (ch == 'p' || ch == 'P') player.togglePause();
        else if (ch == 'q' || ch == 'Q') {
          player.stop();
          break;
        }
      }
    }
  }
  tcsetattr(STDIN_FILENO, TCSANOW, &old_t);
#endif
}

void printUsage(const char* prog) {
  std::cout << "Usage: " << prog << " [options]\n"
            << "  --config <path>              YAML config file (default: configs/default.yml or $OURROSBAG_CONFIG)\n"
            << "  --bag <path>                 Override bag_path from config\n"
            << "  --format <fmt>               PointCloud wire format: xyzi | xyzitrr | mid360\n"
            << "  --timestamp-mode <mode>      Timestamp mode: shifted | bag | realtime (default: shifted)\n"
            << "  --no-sleep                   Play as fast as possible without wall-clock pacing\n"
            << "  --discover                   List topics and message types in the bag and exit\n"
            << "  --record [dir]               Save serialized wire packets to output directory\n"
            << "  --quiet                      Suppress per-message stdout printing\n"
            << "  --help                       Show this help\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string config_path = "configs/default.yml";
  if (const char* env_cfg = std::getenv("OURROSBAG_CONFIG")) {
    if (*env_cfg) config_path = env_cfg;
  }

  std::string bag_override;
  std::string format_override;
  std::string ts_mode_override;
  bool no_sleep = false;
  bool discover = false;
  bool record = false;
  bool quiet = false;
  std::string record_dir = "output/session";

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      return 0;
    } else if (arg == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (arg == "--bag" && i + 1 < argc) {
      bag_override = argv[++i];
    } else if (arg == "--format" && i + 1 < argc) {
      format_override = argv[++i];
    } else if (arg == "--timestamp-mode" && i + 1 < argc) {
      ts_mode_override = argv[++i];
    } else if (arg == "--no-sleep") {
      no_sleep = true;
    } else if (arg == "--discover") {
      discover = true;
    } else if (arg == "--quiet") {
      quiet = true;
    } else if (arg == "--record") {
      record = true;
      if (i + 1 < argc && argv[i + 1][0] != '-') {
        record_dir = argv[++i];
      }
    } else {
      std::cerr << "[ourrosbag] Unknown option: " << arg << "\n";
      printUsage(argv[0]);
      return 2;
    }
  }

  try {
    ourrosbag::BagConfig config;
    if (!bag_override.empty() && config_path == "configs/default.yml") {
      try {
        config = ourrosbag::loadConfig(config_path);
      } catch (...) {
        config = ourrosbag::BagConfig{};
      }
    } else {
      config = ourrosbag::loadConfig(config_path);
    }

    if (!bag_override.empty()) config.bag_path = bag_override;
    if (!format_override.empty()) {
      config.output.pointcloud_format = ourrosbag::parsePointCloudWireFormat(format_override);
    }
    if (!ts_mode_override.empty()) {
      config.playback.timestamp_mode = ourrosbag::parseTimestampMode(ts_mode_override);
    }

    ourrosbag::BagReader reader(config);

    if (discover) {
      const auto topics = reader.availableTopics();
      std::cout << "\n[ourrosbag] Available topics (" << topics.size() << "):\n";
      for (const auto& [topic, msgtype] : topics) {
        std::cout << "  " << topic << "  ->  " << msgtype << "\n";
      }
      return 0;
    }

    std::unique_ptr<ourrosbag::Recorder> recorder;
    if (record) {
      recorder = std::make_unique<ourrosbag::Recorder>(record_dir);
    }

    ourrosbag::MessageDecoder decoder;
    ourrosbag::WireSerializer serializer(config.output);
    ourrosbag::Player player(config);
    if (no_sleep) {
      player.setSleepDisabledForTest(true);
    }

    g_player_for_sig.store(&player);
    std::signal(SIGINT, handleSignal);

    std::cout << "[ourrosbag] Bag: " << config.bag_path << "\n";
    std::cout << "[ourrosbag] PointCloud format: "
              << ourrosbag::pointCloudWireFormatName(config.output.pointcloud_format)
              << ", timestamp_mode: "
              << ourrosbag::timestampModeName(config.playback.timestamp_mode) << "\n";
    if (!no_sleep) {
      std::cout << "[ourrosbag] Press 'p' to pause/resume, 'q' or Ctrl+C to stop.\n";
    }

    std::atomic<bool> kb_done{false};
    std::thread kb_thread;
    if (!no_sleep) {
      kb_thread = std::thread(keyboardLoop, std::ref(player), std::ref(kb_done));
    }

    ourrosbag::WirePacket packet;
    player.run(reader, decoder, [&](const ourrosbag::ParsedMessage& msg) -> bool {
      serializer.serializeInto(msg, packet);
      if (!quiet) {
        std::cout << "[dry-run] [" << packet.output_id << "] "
                  << msg.topic << " (" << packet.bytes.size() << " bytes"
                  << (packet.is_binary ? ", binary" : ", json") << ")\n";
      }
      if (recorder) {
        recorder->record(msg, packet);
      }
      return true;
    });

    kb_done.store(true);
    if (kb_thread.joinable()) kb_thread.join();
    g_player_for_sig.store(nullptr);

    decoder.stats().printSummary();
    if (recorder) recorder->close();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "[ourrosbag] Error: " << e.what() << "\n";
    return 1;
  }
}
