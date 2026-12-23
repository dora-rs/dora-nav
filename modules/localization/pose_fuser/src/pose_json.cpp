#include "pose_json.h"

#include <dora_nav/odom_session.hpp>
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

bool parseOdom(const std::string& s, double& t, Eigen::Isometry3d& T, Eigen::Vector3d& lin, Eigen::Vector3d& ang,
               std::optional<std::string>* session, bool require_session) {
  try {
    if (!session) return !require_session && readOdom(json::parse(s), t, T, lin, ang);
    const auto packet = dora_nav::source::parse_json_strict(s);
    const auto parsed = dora_nav::OdomSession::parse(packet);
    if (require_session && !parsed) return false;
    if (!readOdom(packet, t, T, lin, ang)) return false;
    *session = parsed;
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool readOdom(const json& j, double& t, Eigen::Isometry3d& T, Eigen::Vector3d& lin, Eigen::Vector3d& ang) {
  try {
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

std::string mapOdomToJson(double t, uint32_t seq, const Eigen::Isometry3d& T, std::optional<std::string> session) {
  auto j=poseJson(t, seq, "odom", T);
  if(session)j["odom_session"]=*session;
  return j.dump();
}

std::string mapBaseToJson(double t, uint32_t seq, const Eigen::Isometry3d& T, const Eigen::Vector3d& lin,
                          const Eigen::Vector3d& ang, std::optional<std::string> session) {
  json j = poseJson(t, seq, "base_footprint", T);
  j["twist"] = {{"linear", xyz(lin)}, {"angular", xyz(ang)}};
  if(session)j["odom_session"]=*session;
  return j.dump();
}

dora_nav::source::Basis parseSourcePose(const dora_nav::source::Json& value,const std::string& frame) {
  using namespace dora_nav::source;
  auto basis=parse_basis(value.at("basis"));
  if(value.at("header").at("frame_id")!=frame||value.at("frame")!=frame||!finite_pose(value)||
     !value.at("header").at("timestamp").is_number()||!std::isfinite(value.at("header").at("timestamp").get<double>()))throw std::invalid_argument("pose frame/geometry");
  if(value.at("source_id")!=basis.source_id||boolean(value.at("valid"))!=basis.valid||boolean(value.at("simulated"))!=basis.simulated||
      value.at("source_timestamp")!=(basis.source_timestamp?encode_time(*basis.source_timestamp):Json(nullptr)))throw std::invalid_argument("pose basis mirrors");
  const auto& position=value.at("pose").at("position");const auto& q=value.at("pose").at("orientation");
  const double x=position.at("x"),y=position.at("y"),qx=q.at("x"),qy=q.at("y"),qz=q.at("z"),qw=q.at("w");
  const double yaw=std::atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz));
  for(const auto& item:std::vector<std::pair<std::string,double>>{{"x",x},{"y",y},{"yaw",yaw}}) {
    if(value.contains(item.first)&&(!value.at(item.first).is_number()||!std::isfinite(value.at(item.first).get<double>())||std::abs(value.at(item.first).get<double>()-item.second)>1e-9))throw std::invalid_argument("flat/nested pose disagreement");
  }
  return basis;
}
dora_nav::source::Json mapBaseWithBasis(double t,uint32_t seq,const Eigen::Isometry3d& T,const Eigen::Vector3d& lin,
    const Eigen::Vector3d& ang,dora_nav::source::Basis basis) {
  auto value=nlohmann::json::parse(mapBaseToJson(t,seq,T,lin,ang));
  value["frame"]="map";value["x"]=T.translation().x();value["y"]=T.translation().y();value["yaw"]=std::atan2(T(1,0),T(0,0));
  if(!dora_nav::source::finite_pose(value)||!lin.allFinite()||!ang.allFinite()||!std::isfinite(t)){basis.valid=false;basis.reason="invalid_fused_pose";}
  dora_nav::source::attach_basis(value,basis);return value;
}
dora_nav::source::Json mapOdomWithBasis(double t,uint32_t seq,const Eigen::Isometry3d& T,dora_nav::source::Basis basis) {
  auto value=nlohmann::json::parse(mapOdomToJson(t,seq,T));value["frame"]="map";
  if(!dora_nav::source::finite_pose(value)||!std::isfinite(t)){basis.valid=false;basis.reason="invalid_transform";}
  dora_nav::source::attach_basis(value,basis);return value;
}

}  // namespace pose_fuser
