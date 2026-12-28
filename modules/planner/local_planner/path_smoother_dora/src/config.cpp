#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

#include "message.h"

namespace smoothing {
namespace fs = std::filesystem;
namespace {
void require(bool ok, const std::string& field) {
  if (!ok) throw std::invalid_argument("invalid or missing " + field);
}

std::string readText(const fs::path& file) {
  require(fs::is_regular_file(file) && fs::file_size(file) <= 65536,
          file.string());
  std::ifstream f(file);
  std::string text((std::istreambuf_iterator<char>(f)), {});
  require(!text.empty() && text.find('\0') == std::string::npos, file.string());
  return text;
}

double number(const Json& j, const char* key, double low, double high,
              bool integer = false) {
  require(j.contains(key) && (integer ? j.at(key).is_number_unsigned()
                                      : j.at(key).is_number()),
          key);
  double value = j.at(key).get<double>();
  require(value >= low && value <= high, key);
  return value;
}

std::string trim(const std::string& s) {
  const char* ws = " \t\r\n";
  auto i = s.find_first_not_of(ws);
  return i == s.npos ? "" : s.substr(i, s.find_last_not_of(ws) - i + 1);
}

// Accept only the flat, unquoted map_server subset understood by loadMapYaml.
// Check dimensions before the shared reader allocates its pixel buffer.
void preflight(const fs::path& file) {
  std::istringstream yaml(readText(file));
  std::map<std::string, std::string> fields;
  for (std::string line; std::getline(yaml, line);) {
    line = trim(line);
    if (line.empty() || line.front() == '#') continue;
    auto pos = line.find(':');
    require(pos != line.npos, line);
    auto key = trim(line.substr(0, pos));
    require(fields.emplace(key, trim(line.substr(pos + 1))).second, key);
  }
  for (auto k : {"resolution", "origin", "free_thresh", "occupied_thresh",
                 "negate", "image"})
    require(!fields[k].empty(), k);
  if (fields.count("mode")) require(fields.at("mode") == "trinary", "mode");
  require(fields.size() == 6 + fields.count("mode"), "YAML keys");
  auto scalar = [&](const char* k) {
    size_t end = 0;
    double v = std::stod(fields[k], &end);
    require(end == fields[k].size() && std::isfinite(v), k);
    return v;
  };
  double res = scalar("resolution"), free = scalar("free_thresh"),
         occ = scalar("occupied_thresh");
  require(res >= .001 && res <= 10, "resolution");
  require(free >= 0 && free < occ && occ <= 1, "thresholds");
  require(fields["negate"] == "0" || fields["negate"] == "1", "negate");
  const auto origin = parseJson(fields["origin"]);
  require(origin.is_array() && origin.size() == 3 && origin[2] == 0,
          "origin [x,y,0]");
  for (auto i : {0, 1})
    require(origin[i].is_number() && std::abs(origin[i].get<double>()) <= 1e6,
            "origin");
  auto image = file.parent_path() / fields["image"];
  constexpr size_t max_cells = 16777216;
  require(
      fs::is_regular_file(image) && fs::file_size(image) <= max_cells + 65536,
      "image " + image.string());
  std::ifstream pgm(image, std::ios::binary);
  auto token = [&] {
    pgm >> std::ws;
    while (pgm.peek() == '#') {
      pgm.ignore(65537, '\n');
      pgm >> std::ws;
      require(pgm.tellg() <= 65536, "PGM comments");
    }
    std::string s;
    pgm.width(12);
    pgm >> s;
    require(pgm && pgm.tellg() <= 65535 && s.size() < 12, "PGM header");
    return s;
  };
  require(token() == "P5", "P5 image");
  auto dimension = [&] {
    auto s = token();
    require(s.size() <= 5 && s.find_first_not_of("0123456789") == s.npos,
            "PGM dimension");
    int n = std::stoi(s);
    require(n > 0 && n <= 65536, "PGM dimension");
    return size_t(n);
  };
  auto w = dimension(), h = dimension();
  require(w <= max_cells / h && token() == "255" && pgm.get() == '\n',
          "PGM size/maxval");
  require(fs::file_size(image) == size_t(pgm.tellg()) + w * h,
          "PGM payload length");
}
}  // namespace

Settings loadSettings(const std::string& file) {
  Settings s;
  const Json j = parseJson(readText(file));
  require(j.contains("map_yaml") && j.at("map_yaml").is_string(), "map_yaml");
  auto name = j.at("map_yaml").get<std::string>();
  require(!name.empty() && name.find('\0') == name.npos, "map_yaml");
  s.clearance = number(j, "clearance_m", 0, 10);
  s.trim = number(j, "corner_trim_m", .001, 10);
  s.step = number(j, "sample_step_m", .002, 10);
  s.backtracks = int(number(j, "max_backtracks", 0, 16, true));
  s.max_input = size_t(number(j, "max_input_points", 2, 10000, true));
  s.max_output = size_t(number(j, "max_output_points", 2, 50000, true));
  require(j.size() == 7, "config keys");
  auto yaml = fs::path(file).parent_path() / name;
  try {
    preflight(yaml);
    std::string err;
    if (!nav_costmap::loadMapYaml(yaml.string(), s.map, err))
      throw std::runtime_error(err);
  } catch (const std::exception& e) {
    throw std::runtime_error(yaml.string() + ": " + e.what());
  }
  return s;
}
}  // namespace smoothing
