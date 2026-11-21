// DORA_NAV JSON shapes for pose_fuser: Odometry JSON in / out (super_lio_dora odom, map_base) and the map pose of
// hdl_localization_dora (optional "status": only CORRECTED, or no status at all, counts as a scan-matched pose).
#ifndef POSE_FUSER_POSE_JSON_H_
#define POSE_FUSER_POSE_JSON_H_

#include <cstdint>
#include <string>

#include <Eigen/Geometry>

namespace pose_fuser {

// header.timestamp and pose{position, orientation} are required; twist is optional (zero when absent)
bool parseOdom(const std::string& s, double& t, Eigen::Isometry3d& T, Eigen::Vector3d& lin, Eigen::Vector3d& ang);
bool parseMapPose(const std::string& s, double& t, Eigen::Isometry3d& T, bool& corrected);
std::string mapOdomToJson(double t, uint32_t seq, const Eigen::Isometry3d& T);   // frame map, child odom
std::string mapBaseToJson(double t, uint32_t seq, const Eigen::Isometry3d& T, const Eigen::Vector3d& lin,
                          const Eigen::Vector3d& ang);                             // frame map, child base_footprint

}  // namespace pose_fuser

#endif  // POSE_FUSER_POSE_JSON_H_
