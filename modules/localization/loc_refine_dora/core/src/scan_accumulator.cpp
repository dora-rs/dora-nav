// Plan 5c: ScanAccumulator -- see scan_accumulator.hpp.
#include "superlio_loc_refine/scan_accumulator.hpp"

#include <cmath>
#include <unordered_set>

namespace superlio_loc_refine {

void ScanAccumulator::add(double t, const Eigen::Isometry3d& T_odom_base, const std::vector<Eigen::Vector3f>& pts) {
  Frame f{t, T_odom_base, {}};
  f.pts_odom.reserve(pts.size());
  const Eigen::Isometry3f T = T_odom_base.cast<float>();
  for (const auto& p : pts) f.pts_odom.push_back(T * p);
  frames_.push_back(std::move(f));
  while (!frames_.empty() && t - frames_.front().t > window_s_ + 1e-9) frames_.pop_front();
}

size_t ScanAccumulator::num_points() const {
  size_t n = 0;
  for (const auto& f : frames_) n += f.pts_odom.size();
  return n;
}

std::vector<Eigen::Vector3f> ScanAccumulator::cloud_in_latest_base() const {
  std::vector<Eigen::Vector3f> out;
  if (frames_.empty()) return out;
  const Eigen::Isometry3f inv = frames_.back().T_odom_base.inverse().cast<float>();
  struct H { size_t operator()(const Eigen::Vector3i& k) const {
    return (size_t(k.x()) * 73856093u) ^ (size_t(k.y()) * 19349663u) ^ (size_t(k.z()) * 83492791u); } };
  struct E { bool operator()(const Eigen::Vector3i& a, const Eigen::Vector3i& b) const { return a == b; } };
  std::unordered_set<Eigen::Vector3i, H, E> seen;
  for (const auto& f : frames_)
    for (const auto& p : f.pts_odom) {
      const Eigen::Vector3f q = inv * p;
      const Eigen::Vector3i k = (q / voxel_).array().floor().cast<int>();
      if (seen.insert(k).second) out.push_back(q);
    }
  return out;
}

}  // namespace superlio_loc_refine
