#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>

#include "planner_config.h"
namespace astar_planner {
namespace fs = std::filesystem;
namespace {
constexpr int64_t kMaxPgmBytes = 32LL << 20;
constexpr int64_t kMaxV2Cells = 4194304;
// P5 uses one byte per cell. The file cap bounds the three costmap layers
// and A*'s fixed grids, and signed cell IDs must fit y * width + x.
constexpr int64_t kMaxV1Cells = std::min<int64_t>(kMaxPgmBytes, std::numeric_limits<int>::max());

void require(bool ok, const std::string& msg) {
  if (!ok) throw std::runtime_error(msg);
}
void file(const fs::path& p, size_t limit) {
  require(fs::is_regular_file(p) && fs::file_size(p) > 0 && fs::file_size(p) <= limit && std::ifstream(p).good(),
          p.string() + " missing, unreadable or invalid size");
}
void manifest(const fs::path& dir) {
  auto path = dir / "map_set.yml";
  file(path, 65536);
  auto j = YAML::LoadFile(path.string());
  require(j["frame_id"].as<std::string>() == "map" && !j["source"].as<std::string>().empty() &&
              j["stamp_ns"].as<int64_t>() > 0 && j["keyframes"].as<int>() > 0,
          "map_set.yml metadata");
  for (auto name : {"map.yaml", "map.pgm", "map.pcd"})
    require(j[name].as<std::string>() == name, "map_set.yml member");
  path = dir / "map.pcd";
  file(path, 512ull << 20);
  std::ifstream in(path, std::ios::binary);
  std::string k, fmt;
  char line[4096];
  int64_t points = 0, w = 0, h = 0;
  bool xyz = false, version = false, size = false, type = false;
  for (int i = 0; i < 64 && in.getline(line, sizeof line); i++) {
    std::istringstream s(line);
    if (!(s >> k)) continue;
    if (k == "VERSION") {
      double v;
      version = (s >> v) && v == .7;
    }
    if (k == "FIELDS") {
      std::string x, y, z;
      xyz = (s >> x >> y >> z) && x == "x" && y == "y" && z == "z";
    }
    if (k == "SIZE") {
      int x, y, z;
      size = (s >> x >> y >> z) && x > 0 && y > 0 && z > 0;
    }
    if (k == "TYPE") {
      std::string x, y, z;
      type = (s >> x >> y >> z) && x == "F" && y == "F" && z == "F";
    }
    if (k == "POINTS") s >> points;
    if (k == "WIDTH") s >> w;
    if (k == "HEIGHT") s >> h;
    if (k == "DATA") {
      s >> fmt;
      break;
    }
  }
  if (fmt == "ascii") in >> std::ws;
  require(version && xyz && size && type && points > 0 && points <= 50000000 && w > 0 && h > 0 && w <= points &&
              h <= points && w * h == points &&
              (fmt == "ascii" || fmt == "binary" || fmt == "binary_compressed") && in.peek() != EOF,
          "map.pcd header/data");
}
}  // namespace
bool loadPlannerMap(const PlannerConfig& c, nav_costmap::OccupancyGrid& map, std::string& err) {
  std::string stage = "map_set.yml";
  try {
    auto dir = fs::path(c.map_yaml).parent_path();
    if (c.v2) manifest(dir);
    stage = "map.yaml";
    file(c.map_yaml, 65536);
    auto y = YAML::LoadFile(c.map_yaml);
    auto image = y["image"].as<std::string>();
    require(!image.empty() && image.find(char(0)) == std::string::npos &&
                (!c.v2 || fs::path(image).lexically_normal() == "map.pgm"),
            "image");
    if (!c.v2) {
      // The original reader allowed sparse legacy YAML.
      if (!y["resolution"]) y["resolution"] = .05;
      if (!y["origin"]) y["origin"] = std::vector<double>{0, 0, 0};
      if (y["origin"].IsSequence() && y["origin"].size() == 2) y["origin"].push_back(0);
      if (!y["negate"]) y["negate"] = 0;
      if (!y["free_thresh"]) y["free_thresh"] = .196;
      if (!y["occupied_thresh"]) y["occupied_thresh"] = .65;
    }
    for (auto key : {"image", "resolution", "origin", "negate", "free_thresh", "occupied_thresh"})
      require(y[key].IsDefined(), std::string("missing ") + key);
    double res = y["resolution"].as<double>();
    require(res >= .001 && res <= 10 && c.inflation_radius / res <= 128 && c.goal_tolerance / res <= 1024,
            "resolution / inflation / search radius");
    auto o = y["origin"];
    require(o.IsSequence() && o.size() == 3 && std::abs(o[0].as<double>()) <= 1e6 &&
                std::abs(o[1].as<double>()) <= 1e6 && o[2].as<double>() == 0,
            "origin or yaw");
    double a = y["free_thresh"].as<double>(), b = y["occupied_thresh"].as<double>();
    int neg = y["negate"].as<int>();
    require(a >= 0 && a < b && b <= 1 && (neg == 0 || neg == 1), "thresholds / negate");
    auto path = dir / image;
    stage = path.string();
    file(path, kMaxPgmBytes);
    std::ifstream in(path, std::ios::binary);
    auto skip = [&] {
      while ((in >> std::ws).peek() == '#') in.ignore(65536, '\n');
    };
    std::string magic;
    int64_t w = 0, h = 0, m = 0;
    skip();
    in >> magic;
    skip();
    in >> w;
    skip();
    in >> h;
    skip();
    in >> m;
    require(in && magic == "P5" && m == 255 && w > 0 && w <= 65536 && h > 0 && h <= 65536 &&
                std::isspace(in.get()),
            "P5 dimensions/maxval");
    const int64_t cells = w * h;
    const int64_t limit = c.v2 ? kMaxV2Cells : kMaxV1Cells;
    require(cells <= limit, std::string(c.v2 ? "v2" : "v1") + " P5 cell count " + std::to_string(cells) +
                                " exceeds limit " + std::to_string(limit));
    const auto pixels_start = in.tellg();
    const auto bytes = fs::file_size(path);
    require(pixels_start >= 0 && static_cast<uintmax_t>(pixels_start) <= bytes &&
                bytes - static_cast<uintmax_t>(pixels_start) == static_cast<uintmax_t>(cells),
            "pixel length");
    map.width = static_cast<int>(w);
    map.height = static_cast<int>(h);
    map.resolution = res;
    map.origin_x = o[0].as<double>();
    map.origin_y = o[1].as<double>();
    map.data.resize(static_cast<size_t>(cells));
    for (int r = h - 1; r >= 0; r--)
      for (int x = 0; x < w; x++) {
        int v = in.get();
        require(v != EOF, "truncated");
        double prob = (neg ? v : 255 - v) / 255.;
        map.at(x, r) = prob > b ? 100 : prob < a ? 0 : -1;
      }
    const int64_t side = 2 * std::ceil(c.inflation_radius / res) + 1;
    require(std::count(map.data.begin(), map.data.end(), 100) * side * side <= 500000000, "inflation work limit");
    return true;
  } catch (const std::exception& e) {
    err = c.map_yaml + " (" + stage + "): " + e.what();
    return false;
  }
}
}  // namespace astar_planner
