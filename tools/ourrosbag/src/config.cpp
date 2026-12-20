#include "ourrosbag/config.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <stdexcept>

namespace ourrosbag {

namespace {

std::string trim(const std::string& s) {
  size_t b = 0;
  while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  size_t e = s.size();
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return s.substr(b, e - b);
}

std::string stripComment(const std::string& s) {
  bool in_single = false;
  bool in_double = false;
  for (size_t i = 0; i < s.size(); ++i) {
    if (s[i] == '\'' && !in_double) in_single = !in_single;
    else if (s[i] == '"' && !in_single) in_double = !in_double;
    else if (s[i] == '#' && !in_single && !in_double) {
      return s.substr(0, i);
    }
  }
  return s;
}

std::string unquote(const std::string& s) {
  std::string t = trim(s);
  if (t.size() >= 2 &&
      ((t.front() == '"' && t.back() == '"') || (t.front() == '\'' && t.back() == '\''))) {
    return t.substr(1, t.size() - 2);
  }
  return t;
}

bool parseBool(const std::string& s) {
  std::string low = unquote(s);
  std::transform(low.begin(), low.end(), low.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (low == "true" || low == "yes" || low == "1") return true;
  if (low == "false" || low == "no" || low == "0") return false;
  throw std::runtime_error("Invalid boolean value in config: " + s);
}

bool isNullStr(const std::string& s) {
  std::string low = unquote(s);
  std::transform(low.begin(), low.end(), low.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return low.empty() || low == "null" || low == "~";
}

}  // namespace

PointCloudWireFormat parsePointCloudWireFormat(const std::string& name) {
  std::string up = unquote(name);
  std::transform(up.begin(), up.end(), up.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  if (up.empty() || up == "XYZI" || up == "ARROW") return PointCloudWireFormat::XYZI;
  if (up == "XYZITRR" || up == "FLIO") return PointCloudWireFormat::XYZITRR;
  if (up == "MID360") return PointCloudWireFormat::MID360;
  throw std::invalid_argument("Unsupported pointcloud_format: " + name +
                              " (expected xyzi, xyzitrr, or mid360)");
}

const char* pointCloudWireFormatName(PointCloudWireFormat fmt) {
  switch (fmt) {
    case PointCloudWireFormat::XYZI: return "XYZI";
    case PointCloudWireFormat::XYZITRR: return "XYZITRR";
    case PointCloudWireFormat::MID360: return "MID360";
  }
  return "XYZI";
}

TimestampMode parseTimestampMode(const std::string& name) {
  std::string low = unquote(name);
  std::transform(low.begin(), low.end(), low.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (low.empty() || low == "shifted") return TimestampMode::SHIFTED;
  if (low == "bag") return TimestampMode::BAG;
  if (low == "realtime" || low == "wall") return TimestampMode::REALTIME;
  throw std::invalid_argument("Unsupported timestamp_mode: " + name +
                              " (expected shifted, bag, or realtime)");
}

const char* timestampModeName(TimestampMode mode) {
  switch (mode) {
    case TimestampMode::BAG: return "bag";
    case TimestampMode::SHIFTED: return "shifted";
    case TimestampMode::REALTIME: return "realtime";
  }
  return "shifted";
}

BagConfig loadConfig(const std::string& path) {
  std::ifstream in(path);
  if (!in.is_open()) {
    throw std::runtime_error("Cannot open config file: " + path);
  }

  BagConfig cfg;
  std::string section;
  std::string line;
  while (std::getline(in, line)) {
    std::string clean = stripComment(line);
    if (trim(clean).empty()) continue;

    size_t indent = 0;
    while (indent < clean.size() && clean[indent] == ' ') ++indent;
    std::string t = trim(clean);

    if (indent == 0 && !t.empty() && t[0] != '-') {
      size_t colon = t.find(':');
      if (colon == std::string::npos) continue;
      std::string key = trim(t.substr(0, colon));
      std::string val = trim(t.substr(colon + 1));
      if (key == "bag_path") {
        cfg.bag_path = unquote(val);
        section.clear();
      } else if (key == "topics") {
        section = "topics";
        if (val == "[]") {
          cfg.topics.clear();
          section.clear();
        }
      } else if (key == "playback") {
        section = "playback";
      } else if (key == "output") {
        section = "output";
      } else {
        section.clear();
      }
      continue;
    }

    if (section == "topics" && t.rfind("-", 0) == 0) {
      std::string item = unquote(t.substr(1));
      if (!item.empty()) cfg.topics.push_back(item);
      continue;
    }

    size_t colon = t.find(':');
    if (colon == std::string::npos) continue;
    std::string key = trim(t.substr(0, colon));
    std::string val = trim(t.substr(colon + 1));

    if (section == "playback") {
      if (key == "speed" && !isNullStr(val)) {
        cfg.playback.speed = std::stod(unquote(val));
      } else if (key == "loop" && !isNullStr(val)) {
        cfg.playback.loop = parseBool(val);
      } else if (key == "start_time" && !isNullStr(val)) {
        cfg.playback.start_time = std::stod(unquote(val));
      } else if (key == "end_time") {
        if (isNullStr(val)) cfg.playback.end_time = std::nullopt;
        else cfg.playback.end_time = std::stod(unquote(val));
      } else if (key == "timestamp_mode" && !isNullStr(val)) {
        cfg.playback.timestamp_mode = parseTimestampMode(val);
      }
    } else if (section == "output") {
      if ((key == "pointcloud_format" || key == "format") && !isNullStr(val)) {
        cfg.output.pointcloud_format = parsePointCloudWireFormat(val);
      } else if (key == "imu_accel_scale" && !isNullStr(val)) {
        cfg.output.imu_accel_scale = std::stod(unquote(val));
      } else if (key == "imu_accel_unit" && !isNullStr(val)) {
        std::string u = unquote(val);
        cfg.output.imu_accel_scale = (u == "mps2") ? 1.0 : (1.0 / 9.80665);
      } else if (key == "prefix" && !isNullStr(val)) {
        cfg.output.prefix = unquote(val);
      } else if (key == "lidar_id" && !isNullStr(val)) {
        cfg.output.lidar_id = static_cast<uint8_t>(std::stoul(unquote(val)));
      }
    }
  }

  return cfg;
}

}  // namespace ourrosbag
