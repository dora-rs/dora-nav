#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <vector>

#include "wire.h"

using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

struct Route {
  std::string name;
  std::vector<std::array<double, 2>> points;
};

int main() try {
  const std::vector<Route> routes = {
      {"L", {{1, 1}, {3, 1}, {3, 7}}},
      {"Z", {{1, 1}, {4, 1}, {4, 7}, {8, 7}, {8, 4}, {11, 4}}},
      {"U", {{1, 4}, {4.8, 4}, {4.8, 6.2}, {7.2, 6.2}, {7.2, 4}, {11, 4}}}};
  std::ofstream log("paths.jsonl");
  log.exceptions(std::ios::badbit | std::ios::failbit);
  auto ctx = wire::open();
  auto start = Clock::now(), sent = start;
  size_t index = 0;
  Json request, result, status;
  while (auto e = wire::next(ctx)) {
    auto ty = read_dora_event_type(e.get());
    if (ty == DoraEventType_Unknown) continue;
    if (ty != DoraEventType_Input)
      throw std::runtime_error("flow stopped before completion");
    auto id = wire::read(e, read_dora_input_id);
    auto& route = routes[index];
    if (Clock::now() - sent > std::chrono::seconds(10))
      throw std::runtime_error("timeout: " + route.name);
    if (id == "pulse") {
      if (!request.is_null()) continue;
      sent = Clock::now();
      request = {{"goal_id", route.name},
                 {"header",
                  {{"seq", index + 1},
                   {"frame_id", "map"},
                   {"timestamp",
                    std::chrono::duration<double>(sent - start).count()}}},
                 {"error", false}};
      for (auto p : route.points)
        request["poses"].push_back({{"x", p[0]}, {"y", p[1]}});
      wire::send(ctx, "path", request.dump());
      continue;
    }
    if (request.is_null() || (id != "result" && id != "status")) continue;
    auto data = wire::read(e, read_dora_input_data);
    auto j = Json::parse(data.begin(), data.end());
    auto& seq = id == "status" ? j.at("seq") : j.at("header").at("seq");
    if (j.at("goal_id") != route.name || seq != index + 1) continue;
    if (id == "status") {
      status = std::move(j);
      if (!status.at("success").get<bool>())
        throw std::runtime_error(status.dump());
    } else
      result = std::move(j);
    if (!result.is_null() && !status.is_null()) {
      Json row = {{"input", request}, {"output", result}, {"status", status}};
      log << row.dump() << std::endl;
      std::cout << route.name << " " << status.dump() << std::endl;
      if (++index == routes.size()) return 0;
      request = result = status = nullptr;
    }
  }
  throw std::runtime_error("Dora stream closed early");
} catch (const std::exception& e) {
  std::cerr << "path_smoothing_demo: " << e.what() << '\n';
  return 1;
}
