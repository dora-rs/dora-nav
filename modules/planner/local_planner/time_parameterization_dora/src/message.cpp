#include "message.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>

#include "dora_nav/astar_path.hpp"

namespace timing {
namespace {
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
void require(bool ok, const char* reason = "protocol") {
  if (!ok) throw std::invalid_argument(reason);
}

// Check keys before DOM construction. A DOM callback can rescan the entire
// poses array for discarded elements after each object on older JSON versions.
class Budget final : public nlohmann::json_sax<Json> {
  std::size_t depth = 0, events = 0;
  std::vector<std::set<std::string>> objects;
  bool tick() {
    require(depth <= 12 && ++events <= 400000, "message_budget");
    return true;
  }

 public:
  bool null() override { return tick(); }
  bool boolean(bool) override { return tick(); }
  bool number_integer(number_integer_t) override { return tick(); }
  bool number_unsigned(number_unsigned_t) override { return tick(); }
  bool number_float(number_float_t, const string_t&) override { return tick(); }
  bool string(string_t&) override { return tick(); }
// json_sax gained the binary callback in nlohmann/json 3.8.0.
#if NLOHMANN_JSON_VERSION_MAJOR > 3 || \
    (NLOHMANN_JSON_VERSION_MAJOR == 3 && NLOHMANN_JSON_VERSION_MINOR >= 8)
  bool binary(binary_t&) override { return false; }
#endif
  bool start_object(std::size_t) override {
    objects.emplace_back();
    ++depth;
    return tick();
  }
  bool key(string_t& name) override {
    require(name.size() <= 64 && objects.back().size() < 32, "message_budget");
    require(objects.back().insert(name).second, "duplicate_key");
    return tick();
  }
  bool end_object() override {
    objects.pop_back();
    --depth;
    return tick();
  }
  bool start_array(std::size_t) override {
    ++depth;
    return tick();
  }
  bool end_array() override {
    --depth;
    return tick();
  }
  bool parse_error(std::size_t, const std::string&,
                   const Json::exception&) override {
    return false;
  }
};

Json parse(std::string_view data) {
  require(data.size() <= 8 * 1024 * 1024, "message_budget");
  require(!data.empty() && data.find('\0') == data.npos, "parse");
  Budget budget;
  require(Json::sax_parse(data.begin(), data.end(), &budget), "parse");
  return Json::parse(data.begin(), data.end());
}

void fields(const Json& j, std::initializer_list<std::string_view> names) {
  require(j.is_object());
  for (auto it = j.begin(); it != j.end(); ++it)
    require(std::find(names.begin(), names.end(), it.key()) != names.end(),
            "unsupported_field");
}
double number(const Json& j) {
  require(j.is_number() && std::isfinite(j.get<double>()));
  return j.get<double>();
}
std::size_t count(const Json& j) {
  require(j.is_number_unsigned() && j.get<std::uint64_t>() <= 100000,
          "point_range");
  return j.get<std::size_t>();
}
Json limits(const Limits& l) {
  return {{"v_max_mps", l.v},
          {"a_max_mps2", l.accel},
          {"d_max_mps2", l.decel},
          {"w_max_rad_s", l.omega},
          {"a_lat_max_mps2", l.lateral}};
}

std::vector<XY> decode(const Json& j, Json& status, Config& config) {
  // Extract independently verifiable identity before rejecting payload fields.
  if (j.contains("goal_id") && j.at("goal_id").is_string()) {
    const auto& id = j.at("goal_id").get_ref<const std::string&>();
    if (!id.empty() && id.size() <= 256) {
      status["goal_id"] = id;
      if (j.contains("execution") &&
          dora_nav::execution::valid(j.at("execution"), id))
        status["execution"] = j.at("execution");
    }
  }
  if (j.contains("header") && j.at("header").contains("seq") &&
      j.at("header").at("seq").is_number_unsigned())
    status["seq"] = j.at("header").at("seq");
  if (j.contains("poses") && j.at("poses").is_array())
    status["input_points"] = j.at("poses").size();
  require(j.at("error").is_boolean());
  if (j.contains("reason"))
    require(j.at("reason").is_string() &&
            j.at("reason").get_ref<const std::string&>().size() <= 1024);
  if (j.at("error").get<bool>()) {
    if (j.contains("reason")) status["upstream_reason"] = j.at("reason");
    throw std::invalid_argument("upstream_error");
  }
  const bool v2 = j.contains("interface_version");
  if (v2) {
    require(dora_nav::astar::path(j), "unsupported_path");
    dora_nav::astar::copyPlan(j, status);
  } else {
    fields(j, {"version", "header", "goal_id", "poses", "error", "reason",
               "execution"});
  }
  require(!j.contains("version") || j.at("version") == "Path v1",
          "unsupported_version");
  require(!status["goal_id"].is_null() && !status["seq"].is_null() &&
          !status["input_points"].is_null());
  const auto& h = j.at("header");
  if (!v2) fields(h, {"seq", "timestamp", "frame_id"});
  require(h.at("frame_id") == "map", "frame");
  require(number(h.at("timestamp")) >= 0);
  if (j.contains("execution")) {
    require(status.contains("execution"), "execution");
    const auto& caps = j.at("execution").at("limits");
    auto& l = config.limits;
    l.v = std::min(l.v, number(caps.at("linear_speed_m_s")));
    l.omega = std::min(l.omega, number(caps.at("angular_speed_rad_s")));
    require(l.v >= 1e-6 && l.omega >= 1e-6, "execution_limit");
  }
  const auto& poses = j.at("poses");
  require(poses.size() <= config.max_input, "input_budget");
  std::vector<XY> path;
  path.reserve(poses.size());
  for (const auto& p : poses) {
    fields(p, {"x", "y"});
    path.push_back({number(p.at("x")), number(p.at("y"))});
  }
  return path;
}

std::string encode(const Json& j, const std::vector<Point>& path,
                   const Config& config, Json& status) {
  Json trajectory = {{"version", "time_parameterization.trajectory/v1"},
                     {"goal_id", j.at("goal_id")},
                     {"header", j.at("header")},
                     {"duration_s", path.back().t},
                     {"limits", limits(config.limits)}};
  if (j.contains("interface_version")) dora_nav::astar::copyPlan(j, trajectory);
  if (j.contains("execution")) trajectory["execution"] = j.at("execution");
  double vmax = 0, accel = 0, decel = 0;
  // Serialize incrementally to avoid a second large tree for all output points.
  std::string bytes = trajectory.dump();
  bytes.pop_back();
  bytes += ",\"points\":[";
  for (const auto& p : path) {
    vmax = std::max(vmax, p.v);
    accel = std::max(accel, p.a);
    decel = std::max(decel, -p.a);
    if (bytes.back() != '[') bytes += ',';
    bytes += Json{
        {"x", p.pos.x},
        {"y", p.pos.y},
        {"s_m", p.s},
        {"yaw_rad", p.yaw},
        {"curvature_inv_m", p.curvature},
        {"v_mps", p.v},
        {"a_mps2", p.a},
        {"time_from_start_s",
         p.t}}.dump();
    require(bytes.size() + 2 <= 32 * 1024 * 1024, "output_budget");
  }
  bytes += "]}";
  status.update({{"success", true},
                 {"reason", "ok"},
                 {"output_points", path.size()},
                 {"length_m", path.back().s},
                 {"duration_s", path.back().t},
                 {"peak_v_mps", vmax},
                 {"peak_a_mps2", accel},
                 {"peak_d_mps2", decel}});
  return bytes;
}
}  // namespace

Config load(const std::string& file) {
  std::ifstream stream(file, std::ios::binary);
  require(stream.good(), "cannot open config");
  std::string data(65537, '\0');
  stream.read(data.data(), data.size());
  require(!stream.bad() && stream.gcount() <= 65536, "config read or size");
  data.resize(stream.gcount());
  const auto j = parse(data);
  fields(j,
         {"limits", "sample_step_m", "max_input_points", "max_output_points"});
  const auto& l = j.at("limits");
  fields(l, {"v_max_mps", "a_max_mps2", "d_max_mps2", "w_max_rad_s",
             "a_lat_max_mps2"});
  Config c{{number(l.at("v_max_mps")), number(l.at("a_max_mps2")),
            number(l.at("d_max_mps2")), number(l.at("w_max_rad_s")),
            number(l.at("a_lat_max_mps2"))},
           number(j.at("sample_step_m")),
           count(j.at("max_input_points")),
           count(j.at("max_output_points"))};
  validate(c);
  return c;
}

Reply process(const Config& config, std::string_view data) {
  auto start = Clock::now();
  Json status = {{"version", "time_parameterization.status/v1"},
                 {"success", false},
                 {"reason", "protocol"},
                 {"goal_id", nullptr},
                 {"seq", nullptr},
                 {"input_points", nullptr},
                 {"output_points", 0}};
  std::string trajectory;
  try {
    auto j = parse(data);
    Config effective = config;
    const auto path = decode(j, status, effective);
    trajectory = encode(j, plan(path, effective), effective, status);
  } catch (const std::invalid_argument& e) {
    status["reason"] = e.what();
  } catch (const Json::exception&) {
    status["reason"] = "protocol";
  }
  status["compute_ms"] =
      std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  return {std::move(trajectory), status.dump()};
}
}  // namespace timing
