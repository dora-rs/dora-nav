#pragma once
#include <Eigen/Geometry>
#include <cmath>
#include <optional>

namespace hdl_localization {
inline bool validQuaternion(const Eigen::Quaternionf& q) {
  return std::isfinite(q.norm()) && q.norm() > 1e-6f && q.normalized().coeffs().allFinite();
}

inline bool validTransform(const Eigen::Matrix4f& pose) {
  return pose.allFinite() && validQuaternion(Eigen::Quaternionf(pose.topLeftCorner<3, 3>()));
}
// Testable boundary between the estimator and both numeric outputs.
inline std::optional<Eigen::Matrix4f> checkedBase(bool healthy, const Eigen::Matrix4f& lidar,
                                                  const Eigen::Matrix4f& extrinsic) {
  if (!healthy || !validTransform(lidar) || !validTransform(extrinsic)) return {};
  Eigen::Matrix4f base = lidar * extrinsic;
  if (!validTransform(base)) return {};
  return base;
}
}  // namespace hdl_localization
