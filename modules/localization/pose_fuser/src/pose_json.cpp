#include "pose_json.h"

#include <nlohmann/json.hpp>

namespace pose_fuser {
namespace {
using nlohmann::json;

bool readPose(const json& j, double& t, Eigen::Isometry3d& T) {
  const auto& p = j.at("pose").at("position");
  const auto& q = j.at("pose").at("orientation");
  t = j.at("header").at("timestamp").get<double>();
  Eigen::Quaterniond r(q.at("w").get<double>(), q.at("x").get<double>(), q.at("y").get<double>(),
                       q.at("z").get<double>());
  if (r.norm() < 1e-9) return false;
  T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(p.at("x").get<double>(), p.at("y").get<double>(), p.at("z").get<double>());
  T.linear() = r.normalized().toRotationMatrix();
  return true;
}

Eigen::Vector3d vec(const json& j) { return {j.at("x").get<double>(), j.at("y").get<double>(), j.at("z").get<double>()}; }
json xyz(const Eigen::Vector3d& v) { return {{"x", v.x()}, {"y", v.y()}, {"z", v.z()}}; }

json poseJson(double t, uint32_t seq, const char* child, const Eigen::Isometry3d& T) {
  const Eigen::Quaterniond q(T.linear());
  return {{"header", {{"timestamp", t}, {"seq", seq}, {"frame_id", "map"}, {"child_frame_id", child}}},
          {"pose", {{"position", xyz(T.translation())},
                    {"orientation", {{"x", q.x()}, {"y", q.y()}, {"z", q.z()}, {"w", q.w()}}}}}};
}
}  // namespace

bool parseOdom(const std::string& s, double& t, Eigen::Isometry3d& T, Eigen::Vector3d& lin, Eigen::Vector3d& ang) {
  try {
    const json j = json::parse(s);
    if (!readPose(j, t, T)) return false;
    lin.setZero(); ang.setZero();
    if (j.contains("twist")) {
      if (j["twist"].contains("linear")) lin = vec(j["twist"]["linear"]);
      if (j["twist"].contains("angular")) ang = vec(j["twist"]["angular"]);
    }
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool parseMapPose(const std::string& s, double& t, Eigen::Isometry3d& T, bool& corrected) {
  try {
    const json j = json::parse(s);
    if (!readPose(j, t, T)) return false;
    corrected = !j.contains("status") || j["status"].get<std::string>() == "CORRECTED";
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

std::string mapOdomToJson(double t, uint32_t seq, const Eigen::Isometry3d& T) {
  return poseJson(t, seq, "odom", T).dump();
}

std::string mapBaseToJson(double t, uint32_t seq, const Eigen::Isometry3d& T, const Eigen::Vector3d& lin,
                          const Eigen::Vector3d& ang) {
  json j = poseJson(t, seq, "base_footprint", T);
  j["twist"] = {{"linear", xyz(lin)}, {"angular", xyz(ang)}};
  return j.dump();
}

}  // namespace pose_fuser
