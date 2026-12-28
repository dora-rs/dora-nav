// DORA_NAV JSON shapes for pose_fuser: Odometry JSON in / out (super_lio_dora odom, map_base) and the map pose of
// hdl_localization_dora (optional "status": only CORRECTED, or no status at all, counts as a scan-matched pose).
#ifndef POSE_FUSER_POSE_JSON_H_
#define POSE_FUSER_POSE_JSON_H_

#include <cstdint>
#include <string>
#include <dora_nav/source_derive.hpp>

#include <Eigen/Geometry>

namespace pose_fuser {

// header.timestamp and pose{position, orientation} are required; twist is optional (zero when absent)
bool readOdom(const dora_nav::source::Json& packet, double& t, Eigen::Isometry3d& T,
              Eigen::Vector3d& lin, Eigen::Vector3d& ang);
// Legacy /1 callers pass session to validate the optional identity along with the odometry.
bool parseOdom(const std::string& s, double& t, Eigen::Isometry3d& T, Eigen::Vector3d& lin, Eigen::Vector3d& ang,
               std::optional<std::string>* session = nullptr, bool require_session = false);
bool parseMapPose(const std::string& s, double& t, Eigen::Isometry3d& T, bool& corrected);
std::string mapOdomToJson(double t, uint32_t seq, const Eigen::Isometry3d& T, std::optional<std::string> session={});   // frame map, child odom
std::string mapBaseToJson(double t, uint32_t seq, const Eigen::Isometry3d& T, const Eigen::Vector3d& lin,
                          const Eigen::Vector3d& ang, std::optional<std::string> session={});                             // frame map, child base_footprint

dora_nav::source::Basis parseSourcePose(const dora_nav::source::Json&,const std::string& frame);
dora_nav::source::Json mapBaseWithBasis(double t,uint32_t seq,const Eigen::Isometry3d& T,const Eigen::Vector3d& lin,
    const Eigen::Vector3d& ang,dora_nav::source::Basis basis);
dora_nav::source::Json mapOdomWithBasis(double t,uint32_t seq,const Eigen::Isometry3d& T,dora_nav::source::Basis basis);

}  // namespace pose_fuser

#endif  // POSE_FUSER_POSE_JSON_H_
