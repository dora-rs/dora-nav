#include <iostream>

#include "message.h"
#include "wire.h"

int main(int argc, char** argv) try {
  if (argc != 2)
    throw std::invalid_argument("usage: path_smoother_dora_node CONFIG.json");
  auto cfg = smoothing::loadSettings(argv[1]);
  auto ctx = wire::open();
  while (auto event = wire::next(ctx)) {
    switch (read_dora_event_type(event.get())) {
      case DoraEventType_Stop:
      case DoraEventType_InputClosed:
        return 0;
      case DoraEventType_Input:
        if (wire::read(event, read_dora_input_id) == "path") {
          auto reply =
              smoothing::process(cfg, wire::read(event, read_dora_input_data));
          if (reply.path) wire::send(ctx, "smoothed_path", reply.path->dump());
          wire::send(ctx, "smooth_status", reply.status.dump());
        }
        break;
      case DoraEventType_Error:
        throw std::runtime_error("Dora error event");
      default:
        std::cerr << "[path_smoother] ignoring unknown event\n";
    }
  }
  return 0;
} catch (const std::exception& e) {
  std::cerr << "[path_smoother] " << (argc > 1 ? argv[1] : "") << " "
            << e.what() << '\n';
  return 1;
}
