// Plan 5c test scenes: synthetic rooms (map) and scans taken from a known base pose. Seeded, deterministic.
#pragma once
#include <Eigen/Geometry>
#include <cmath>
#include <random>
#include <vector>

namespace scene {
using Pts = std::vector<Eigen::Vector3f>;

inline void wall(Pts& out, Eigen::Vector2f a, Eigen::Vector2f b, float h, float step = 0.05f) {
  const float len = (b - a).norm();
  for (float s = 0; s <= len; s += step)
    for (float z = 0; z <= h; z += step) {
      Eigen::Vector2f p = a + (b - a) * (s / len);
      out.emplace_back(p.x(), p.y(), z);
    }
}
inline void floor_rect(Pts& out, float x0, float y0, float x1, float y1, float step = 0.05f) {
  for (float x = x0; x <= x1; x += step)
    for (float y = y0; y <= y1; y += step) out.emplace_back(x, y, 0.f);
}
// axis-aligned box sides + top
inline void box(Pts& out, float cx, float cy, float sx, float sy, float sz, float step = 0.05f) {
  Eigen::Vector2f c(cx, cy), h(sx / 2, sy / 2);
  wall(out, c + Eigen::Vector2f(-h.x(), -h.y()), c + Eigen::Vector2f(h.x(), -h.y()), sz, step);
  wall(out, c + Eigen::Vector2f(h.x(), -h.y()), c + Eigen::Vector2f(h.x(), h.y()), sz, step);
  wall(out, c + Eigen::Vector2f(h.x(), h.y()), c + Eigen::Vector2f(-h.x(), h.y()), sz, step);
  wall(out, c + Eigen::Vector2f(-h.x(), h.y()), c + Eigen::Vector2f(-h.x(), -h.y()), sz, step);
  for (float x = cx - h.x(); x <= cx + h.x(); x += step)
    for (float y = cy - h.y(); y <= cy + h.y(); y += step) out.emplace_back(x, y, sz);
}
// 8 x 5 m, 2.5 m high, floor -- perfectly symmetric (180 deg about the centre, and mirror)
inline Pts symmetric_room() {
  Pts m;
  wall(m, {0, 0}, {8, 0}, 2.5f); wall(m, {8, 0}, {8, 5}, 2.5f);
  wall(m, {8, 5}, {0, 5}, 2.5f); wall(m, {0, 5}, {0, 0}, 2.5f);
  floor_rect(m, 0, 0, 8, 5);
  return m;
}
// same room with an L-shaped corner cut-out and 3 boxes of different sizes -- no symmetry
inline Pts asymmetric_room() {
  Pts m;
  wall(m, {0, 0}, {8, 0}, 2.5f); wall(m, {8, 0}, {8, 3.5f}, 2.5f);
  wall(m, {8, 3.5f}, {6.5f, 3.5f}, 2.5f); wall(m, {6.5f, 3.5f}, {6.5f, 5}, 2.5f);   // L corner
  wall(m, {6.5f, 5}, {0, 5}, 2.5f); wall(m, {0, 5}, {0, 0}, 2.5f);
  floor_rect(m, 0, 0, 8, 5);
  box(m, 1.5f, 1.0f, 0.6f, 0.4f, 0.8f);
  box(m, 5.0f, 4.2f, 1.0f, 0.5f, 1.2f);
  box(m, 7.3f, 1.2f, 0.4f, 0.4f, 0.5f);
  return m;
}
inline Eigen::Isometry3d pose2d(double x, double y, double yaw_deg) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << x, y, 0;
  T.linear() = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}
// map points within range of the base pose, in the base frame, keep fraction, + gaussian noise
inline Pts scan_from(const Pts& map, const Eigen::Isometry3d& T_map_base, double range = 10.0, double keep = 0.6,
                     double noise = 0.01, unsigned seed = 7) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0, 1);
  std::normal_distribution<double> n(0, noise);
  const Eigen::Isometry3d inv = T_map_base.inverse();
  Pts out;
  for (const auto& p : map) {
    Eigen::Vector3d q = inv * p.cast<double>();
    if (q.head<2>().norm() > range || u(rng) > keep) continue;
    out.emplace_back(float(q.x() + n(rng)), float(q.y() + n(rng)), float(q.z() + n(rng)));
  }
  return out;
}
}  // namespace scene
