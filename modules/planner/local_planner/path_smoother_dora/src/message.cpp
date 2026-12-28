#include "message.h"

#include <chrono>
#include <set>
#include <stdexcept>

#include "dora_nav/astar_path.hpp"

namespace smoothing {

Json parseJson(std::string_view text) {
  using Event = Json::parse_event_t;
  std::vector<std::set<std::string>> keys;
  size_t events = 0;
  auto guard = [&](int depth, Event e, Json& value) {
    if (depth > 16 || ++events > 100000)
      throw std::invalid_argument("JSON complexity");
    if (e == Event::object_start) keys.emplace_back();
    if (e == Event::key && !keys.back().insert(value.get<std::string>()).second)
      throw std::invalid_argument("duplicate JSON key");
    if (e == Event::object_end) keys.pop_back();
    return true;
  };
  if (text.empty()) throw std::invalid_argument("empty JSON");
  if (text.find('\0') != text.npos) throw std::invalid_argument("embedded NUL");
  return Json::parse(text.begin(), text.end(), guard);
}

namespace {
void metrics(Json& status, const std::string& prefix,
             const std::optional<Metrics>& m) {
  status[prefix + "length_m"] = m ? Json(m->length) : Json(nullptr);
  status[prefix + "max_turn_rad"] = m ? Json(m->max_turn) : Json(nullptr);
  status[prefix + "sum_turn_sq_rad2"] =
      m ? Json(m->sum_squared) : Json(nullptr);
}

bool ordinary(const Json& j) {
  for (auto it = j.begin(); it != j.end(); ++it) {
    const auto& k = it.key();
    if (k != "header" && k != "goal_id" && k != "execution" && k != "poses" &&
        k != "error" && k != "reason")
      return false;
  }
  if (j["poses"].is_array())
    for (const auto& p : j["poses"]) {
      if (p.is_object())
        for (auto it = p.begin(); it != p.end(); ++it)
          if (it.key() != "x" && it.key() != "y") return false;
    }
  return true;
}

void handle(const Settings& cfg, std::string_view bytes, Reply& reply) {
  auto& s = reply.status;
  if (bytes.size() > 1048576) {
    s["reason"] = "message_too_large";
    return;
  }
  Json j;
  try {
    j = parseJson(bytes);
  } catch (const std::exception&) {
    s["reason"] = "invalid_json";
    return;
  }
  if (!j.is_object()) return;
  auto& h = j["header"];
  auto& id = j["goal_id"];
  auto& poses = j["poses"];
  if (poses.is_array()) s["input_points"] = poses.size();
  if (id.is_string() && !id.get_ref<const std::string&>().empty())
    s["goal_id"] = id;
  if (h.is_object() && h["seq"].is_number_unsigned()) s["seq"] = h["seq"];

  // Keep trusted correlation data even when the path protocol is unsupported.
  const bool has_execution = j.contains("execution");
  const bool valid_execution =
      has_execution && !s["goal_id"].is_null() &&
      dora_nav::execution::valid(j.at("execution"),
                                 id.get_ref<const std::string&>());
  if (valid_execution) s["execution"] = j.at("execution");

  const bool v2 = j.contains("interface_version");
  if (v2 ? !dora_nav::astar::path(j) : !ordinary(j)) {
    s["reason"] = "unsupported_path";
    return;
  }
  if (s["seq"].is_null() || s["goal_id"].is_null() ||
      !h["timestamp"].is_number() || h["timestamp"].get<double>() < 0 ||
      !h["frame_id"].is_string())
    return;
  if (v2) dora_nav::astar::copyPlan(j, s);
  if (!v2 && h.size() != 3) {
    s["reason"] = "unsupported_path";
    return;
  }
  if (has_execution && !valid_execution) return;
  if (h["frame_id"] != "map") {
    s["reason"] = "wrong_frame";
    return;
  }

  // A matching error envelope can terminate a goal in Pure Pursuit.
  // Only create one for an identified, ordinary map request.
  Json envelope = {{"header", h},
                   {"goal_id", id},
                   {"error", true},
                   {"poses", Json::array()}};
  if (valid_execution) envelope["execution"] = j.at("execution");
  if (!v2) reply.path = std::move(envelope);
  if (!j["error"].is_boolean() ||
      (j.contains("reason") && !j["reason"].is_string()))
    return;
  if (j["error"] == true) {
    auto reason = j.value("reason", std::string());
    s["reason"] = reason.empty() ? "upstream_error" : reason;
    return;
  }
  if (!poses.is_array()) return;
  if (poses.size() > cfg.max_input) {
    s["reason"] = "too_many_points";
    return;
  }
  Path input;
  for (const auto& p : poses) {
    if (!p.contains("x") || !p.contains("y") || !p["x"].is_number() ||
        !p["y"].is_number()) {
      s["reason"] = "invalid_point";
      return;
    }
    input.push_back({p["x"].get<double>(), p["y"].get<double>()});
  }
  // The static map cannot certify shortcuts across live scan obstacles or
  // keep-out zones. Preserve the planner's checked polyline and key indices.
  auto r = smooth(cfg, input, v2);
  s["reason"] = r.reason;
  s["kept_points"] = r.kept;
  metrics(s, "input_", r.before);
  metrics(s, "", r.after);
  if (r.path.empty()) return;
  s["success"] = true;
  s["changed"] = r.changed;
  s["points"] = r.path.size();
  if (v2) {
    reply.path = std::move(j);
    return;
  }
  auto& out = *reply.path;
  out["error"] = false;
  for (auto p : r.path) out["poses"].push_back({{"x", p.x}, {"y", p.y}});
}
}  // namespace

Reply process(const Settings& cfg, std::string_view bytes) {
  using Clock = std::chrono::steady_clock;
  auto start = Clock::now();
  Reply reply;
  auto& s = reply.status;
  s = {{"version", "path_smoother.status/v1"},
       {"success", false},
       {"changed", false},
       {"goal_id", nullptr},
       {"seq", nullptr},
       {"reason", "invalid_path"},
       {"input_points", nullptr},
       {"points", 0},
       {"kept_points", 0}};
  metrics(s, "input_", {});
  metrics(s, "", {});
  handle(cfg, bytes, reply);
  if (reply.path && !s["success"].get<bool>())
    (*reply.path)["reason"] = s["reason"];
  s["duration_s"] = std::chrono::duration<double>(Clock::now() - start).count();
  return reply;
}
}  // namespace smoothing
