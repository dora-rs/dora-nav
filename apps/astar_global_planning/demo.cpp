// Finite source and observer in one node. Only advance when the response is
// complete.
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <nlohmann/json.hpp>
extern "C" {
#include "node_api.h"
}
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
int main() try {
  Json steps = Json::parse(std::ifstream("steps.json"));
  std::ofstream results("results.jsonl");
  std::unique_ptr<void, decltype(&free_dora_context)> ctx(init_dora_context_from_env(), free_dora_context);
  if (!ctx) return 2;
  size_t next = 0;
  auto start = Clock::now();
  std::map<uint64_t, Json> paths, statuses;
  bool waiting = false;
  uint64_t awaiting_pose = 0;
  while (true) {
    std::unique_ptr<void, decltype(&free_dora_event)> event(dora_next_event(ctx.get()), free_dora_event);
    if (!event || read_dora_event_type(event.get()) == DoraEventType_Stop) break;
    if (read_dora_event_type(event.get()) != DoraEventType_Input) continue;
    char *id, *data;
    size_t n, len;
    read_dora_input_id(event.get(), &id, &n);
    read_dora_input_data(event.get(), &data, &len);
    std::string port(id, n);
    if (port == "pose_ready" && awaiting_pose && Json::parse(data, data + len).at("header_seq") == awaiting_pose) {
      waiting = false;
      awaiting_pose = 0;
    }
    if (port == "costmap") {
      std::cout << "costmap bytes " << len << std::endl;
      std::ofstream("costmap.bin", std::ios::binary).write(data, len);
    } else if (port == "path" || port == "plan_status") {
      auto j = Json::parse(data, data + len);
      auto plan = j.at("plan_id").get<uint64_t>();
      (port == "path" ? paths : statuses)[plan] = j;
      if (statuses.count(plan) && (!statuses.at(plan).at("success").get<bool>() || paths.count(plan))) {
        auto& s = statuses.at(plan);
        double latency = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        results << Json{{"status", s}, {"path", paths[plan]}, {"elapsed_ms", latency}}.dump() << std::endl;
        std::cout << s["goal_id"] << " revision " << s["revision"] << " reason " << s["reason"] << " length "
                  << s["length_m"] << " m points " << s["waypoints"] << " planning " << s["plan_ms"]
                  << " ms round trip " << latency << " ms" << std::endl;
        paths.erase(plan);
        statuses.erase(plan);
        waiting = false;
        if (next == steps.size()) return 0;
      }
    }
    if (waiting && Clock::now() - start > std::chrono::seconds(10))
      throw std::runtime_error("timeout awaiting response " + std::to_string(next));
    if (!waiting && port == "pulse") {
      start = Clock::now();
      for (const auto& message : steps.at(next++)) {
        auto name = message.at(0).get<std::string>();
        if (name == "pose") awaiting_pose = message.at(1).at("header").at("header_seq").get<uint64_t>();
        auto bytes = message.at(1).dump();
        if (dora_send_output(ctx.get(), name.data(), name.size(), bytes.data(), bytes.size()) != 0)
          throw std::runtime_error("send failed " + name);
      }
      waiting = true;
    }
  }
  return 1;
} catch (const std::exception& e) {
  std::cerr << e.what() << std::endl;
  return 2;
}
