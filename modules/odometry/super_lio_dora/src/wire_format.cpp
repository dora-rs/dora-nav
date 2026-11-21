#include "wire_format.h"

#include <cstring>
#include <nlohmann/json.hpp>

namespace super_lio_dora {

namespace {
constexpr size_t kMid360Header = 20;
constexpr size_t kMid360Point = 24;
template <typename T>
T get(const char* p) { T v; std::memcpy(&v, p, sizeof(T)); return v; }
template <typename T>
void put(std::vector<char>& b, size_t off, const T& v) { std::memcpy(b.data() + off, &v, sizeof(T)); }
}  // namespace

bool parseMid360(const char* data, size_t len, double& stamp, std::vector<Mid360Point>& pts) {
  if (data == nullptr || len < kMid360Header || (len - kMid360Header) % kMid360Point != 0) return false;
  // header pad bytes are zero in every MID360 producer; an XYZI frame (12 + 16 N bytes) can match the length rule
  // (N = 2 mod 3) but carries the stamp's high bytes there
  for (const size_t i : {4, 5, 6, 7, 17, 18, 19}) if (data[i] != 0) return false;
  stamp = get<double>(data + 8);
  const size_t n = (len - kMid360Header) / kMid360Point;
  pts.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const char* o = data + kMid360Header + i * kMid360Point;
    auto& p = pts[i];
    p.x = get<float>(o); p.y = get<float>(o + 4); p.z = get<float>(o + 8); p.intensity = get<float>(o + 12);
    p.offset_ns = get<uint32_t>(o + 16);
    p.tag = static_cast<uint8_t>(o[20]); p.line = static_cast<uint8_t>(o[21]);
  }
  return true;
}

bool toLidarData(double stamp, const std::vector<Mid360Point>& pts, int filter_rate, double blind2,
                 double maxrange2, LI2Sup::LidarData& out) {
  const size_t ptsize = pts.size();
  if (ptsize < 10) return false;                       // ROSWrapper: if (msg->point_num < 10) return;
  const size_t step = filter_rate > 0 ? static_cast<size_t>(filter_rate) : 1;
  out.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());
  out.pc->reserve(ptsize / step + 1);
  double offset_time = 0.0;
  for (size_t i = 0; i < ptsize; i += step) {
    const auto& pt = pts[i];
    const auto tag = pt.tag & 0x30;
    if (tag == 0x10 || tag == 0x00) {
      const auto dis = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if (dis > blind2 && dis < maxrange2) {
        offset_time = pt.offset_ns * 1e-9;
        out.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity, offset_time);
      }
    }
  }
  out.start_time = stamp;
  out.end_time = out.start_time + offset_time;
  return true;
}

bool parseImuJson(const char* data, size_t len, LI2Sup::IMUData& out) {
  try {
    const auto j = nlohmann::json::parse(data, data + len);
    const auto& a = j.at("linear_acceleration");
    const auto& w = j.at("angular_velocity");
    out.secs = j.at("header").at("timestamp").get<double>();
    out.acc = BASIC::V3(a.at("x").get<double>(), a.at("y").get<double>(), a.at("z").get<double>());
    out.gyr = BASIC::V3(w.at("x").get<double>(), w.at("y").get<double>(), w.at("z").get<double>());
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

std::string odomToJson(double stamp, uint32_t seq, const Eigen::Vector3d& p, const Eigen::Quaterniond& q,
                       const Eigen::Vector3d& v_lin, const Eigen::Vector3d& v_ang, const char* frame_id,
                       const char* child_frame_id) {
  nlohmann::json j;
  j["header"] = {{"timestamp", stamp}, {"seq", seq}, {"frame_id", frame_id}, {"child_frame_id", child_frame_id}};
  j["pose"]["position"] = {{"x", p.x()}, {"y", p.y()}, {"z", p.z()}};
  j["pose"]["orientation"] = {{"x", q.x()}, {"y", q.y()}, {"z", q.z()}, {"w", q.w()}};
  j["twist"]["linear"] = {{"x", v_lin.x()}, {"y", v_lin.y()}, {"z", v_lin.z()}};
  j["twist"]["angular"] = {{"x", v_ang.x()}, {"y", v_ang.y()}, {"z", v_ang.z()}};
  return j.dump();
}

std::vector<char> cloudToXyzi(double stamp, const BASIC::CloudPtr& pc) {
  const uint32_t n = pc ? static_cast<uint32_t>(pc->size()) : 0;
  std::vector<char> b(12 + static_cast<size_t>(n) * 16);
  put(b, 0, stamp); put(b, 8, n);
  for (uint32_t i = 0; i < n; ++i) {
    const auto& q = pc->points[i];
    const float v[4] = {q.x, q.y, q.z, q.intensity};
    std::memcpy(b.data() + 12 + static_cast<size_t>(i) * 16, v, sizeof(v));
  }
  return b;
}

}  // namespace super_lio_dora
