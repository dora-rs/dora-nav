#pragma once

#include <cmath>
#include <nlohmann/json.hpp>

#include "execution_contract.hpp"

namespace dora_nav::astar {
using Json = nlohmann::json;

inline bool identity(const Json& j) {
  if (!j.contains("interface_version") || !j["interface_version"].is_number_integer() ||
      j["interface_version"] != 2 || !j.contains("plan_id") || !j["plan_id"].is_number_unsigned() ||
      j["plan_id"] == 0 || !j.contains("revision") || !j["revision"].is_number_unsigned() ||
      !j.contains("goal_id") || !j["goal_id"].is_string())
    return false;
  const auto& id = j["goal_id"].get_ref<const std::string&>();
  return !id.empty() && id.size() <= 256 &&
         (!j.contains("execution") || execution::valid(j["execution"], id));
}

inline bool header(const Json& j, const char* frame) {
  if (!j.contains("header") || !j["header"].is_object()) return false;
  const auto& h = j["header"];
  return h.size() == 9 && h.contains("seq") && h["seq"].is_number_unsigned() && h["seq"] == j.at("plan_id") &&
         h.contains("header_seq") && h["header_seq"].is_number_unsigned() && h["header_seq"] == h["seq"] &&
         h.contains("timestamp") && h["timestamp"].is_number() && h["timestamp"] >= 0 &&
         h.contains("frame_id") && h["frame_id"] == frame && h.contains("source") &&
         h["source"] == "astar_planner" && h.contains("stamp_ns") &&
         (h["stamp_ns"].is_null() || h["stamp_ns"].is_number_unsigned()) && h.contains("clock_domain") &&
         h["clock_domain"].is_string() && h.contains("reason") && h["reason"].is_string() &&
         h.contains("validity") && (h["validity"] == "ok" || h["validity"] == "unknown");
}

// Only forward A* geometry. Never erase unrecognized control fields (e.g. reverse/cusp).
inline bool path(const Json& j) {
  if (!identity(j) || !header(j, "map") || !j.contains("schema") || j["schema"] != "path/v1" ||
      !j.contains("error") || j["error"] != false || !j.contains("poses") || !j["poses"].is_array() ||
      !j.contains("key_waypoints") || !j["key_waypoints"].is_array() || j.size() != 9 + j.count("execution"))
    return false;
  const auto& poses = j["poses"];
  const auto& keys = j["key_waypoints"];
  if (poses.empty() || poses.size() > 100000 || keys.empty() || keys.front() != 0 ||
      keys.back() != poses.size() - 1)
    return false;
  for (size_t i = 0; i < keys.size(); ++i)
    if (!keys[i].is_number_unsigned() || (i && keys[i] <= keys[i - 1])) return false;
  for (const auto& p : poses) {
    if (p.size() != 2) return false;
    for (auto k : {"x", "y"})
      if (!p.contains(k) || !p[k].is_number() || !(std::abs(p[k].get<double>()) <= 1e6)) return false;
  }
  return true;
}

inline void copyPlan(const Json& j, Json& out) {
  for (auto key : {"interface_version", "plan_id", "revision"}) out[key] = j.at(key);
}
}  // namespace dora_nav::astar
