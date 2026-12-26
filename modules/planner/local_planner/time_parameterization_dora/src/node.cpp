#include <iostream>

#include "channel.h"
#include "message.h"

int main(int argc, char** argv) try {
  if (argc != 2)
    throw std::invalid_argument(
        "usage: time_parameterization_dora_node CONFIG.json");
  timing::Config config;
  try {
    config = timing::load(argv[1]);
  } catch (const std::exception& e) {
    std::cerr << "config " << argv[1] << ": " << e.what() << '\n';
    return 1;
  }
  timing::Channel channel;
  while (auto event = channel.next()) {
    switch (read_dora_event_type(event.get())) {
      case DoraEventType_Stop:
      case DoraEventType_InputClosed:
        return 0;
      case DoraEventType_Input:
        if (channel.view(event, read_dora_input_id) == "path") {
          const auto reply = timing::process(
              config, channel.view(event, read_dora_input_data));
          if (!reply.trajectory.empty())
            channel.send("trajectory", reply.trajectory);
          channel.send("timing_status", reply.status);
        }
        break;
      default:
        throw std::runtime_error("Dora error or unknown event");
    }
  }
  return 0;
} catch (const std::exception& e) {
  std::cerr << "[time_parameterization] " << e.what() << '\n';
  return 1;
}
