// Plan 5c: RelocSolver -- see reloc_solver.hpp.
#include "superlio_loc_refine/reloc_solver.hpp"

#include <chrono>
#include <cmath>
#include <kiss_matcher/KISSMatcher.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <algorithm>
#include <cstdio>
#include <unordered_set>

namespace superlio_loc_refine {
namespace {
std::vector<Eigen::Vector3f> voxelize(const std::vector<Eigen::Vector3f>& pts, float v) {
  struct H { size_t operator()(const Eigen::Vector3i& k) const {
    return (size_t(k.x()) * 73856093u) ^ (size_t(k.y()) * 19349663u) ^ (size_t(k.z()) * 83492791u); } };
  struct E { bool operator()(const Eigen::Vector3i& a, const Eigen::Vector3i& b) const { return a == b; } };
  std::unordered_set<Eigen::Vector3i, H, E> seen;
  std::vector<Eigen::Vector3f> out;
  for (const auto& p : pts) {
    Eigen::Vector3i k = (p / v).array().floor().cast<int>();
    if (seen.insert(k).second) out.push_back(p);
  }
  return out;
}
double yaw_of(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
}  // namespace

struct RelocSolver::Impl {
  std::vector<Eigen::Vector3f> map_km;                     // KISS-Matcher target (pre-voxelized)
  small_gicp::PointCloud::Ptr map_cloud;                   // small_gicp target with covariances
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> map_tree;
  // 2D likelihood field of the map's height band, for the global ambiguity search
  Eigen::Vector2d origin = Eigen::Vector2d::Zero();
  int w = 0, h = 0;
  std::vector<float> field;
  float at(double x, double y, double res) const {
    const int i = int(std::floor((x - origin.x()) / res)), j = int(std::floor((y - origin.y()) / res));
    return (i < 0 || j < 0 || i >= w || j >= h) ? 0.f : field[size_t(j) * w + i];
  }

  // fraction of the scan's non-floor points (base z >= zmin) within d of the map after T; the floor matches at
  // any yaw, so counting it would make every wrong solution look ~40% good
  double overlap(const small_gicp::PointCloud& src, const Eigen::Isometry3d& T, double d, double zmin) const {
    size_t hit = 0, n = 0;
    for (size_t i = 0; i < src.size(); ++i) {
      if (src.point(i).z() < zmin) continue;
      ++n;
      const Eigen::Vector4d q = T * src.point(i);
      size_t k; double sq;
      if (map_tree->nearest_neighbor_search(q, &k, &sq) && sq <= d * d) ++hit;
    }
    return n ? double(hit) / double(n) : 0.0;
  }
};

RelocSolver::RelocSolver(std::vector<Eigen::Vector3f> map_points, RelocParams p) : p_(p), impl_(new Impl) {
  impl_->map_km = voxelize(map_points, p_.km_voxel * 0.5f);
  std::tie(impl_->map_cloud, impl_->map_tree) = small_gicp::preprocess_points(map_points, p_.gicp_downsample, 20, 4);
  // likelihood field: occupied cells of the height band, then exp(-d^2/2s^2) by a bounded brute-force spread
  Eigen::Vector2d lo(1e9, 1e9), hi(-1e9, -1e9);
  std::vector<Eigen::Vector2d> band;
  for (const auto& q : map_points)
    if (q.z() >= p_.band_zmin && q.z() <= p_.band_zmax) {
      band.emplace_back(q.x(), q.y());
      lo = lo.cwiseMin(band.back()); hi = hi.cwiseMax(band.back());
    }
  if (band.empty()) {   // final review I2a: without the field the ambiguity search cannot run -> every solve rejects
    std::fprintf(stderr, "RelocSolver: no map points in the height band [%.2f, %.2f] m -- relocalization will reject "
                         "everything (no_ambiguity_check); is the map floor at z ~ 0?\n", p_.band_zmin, p_.band_zmax);
    return;
  }
  const double res = p_.grid_res, pad = 3 * p_.field_sigma;
  impl_->origin = lo - Eigen::Vector2d(pad, pad);
  impl_->w = int(std::ceil((hi.x() - lo.x() + 2 * pad) / res)) + 1;
  impl_->h = int(std::ceil((hi.y() - lo.y() + 2 * pad) / res)) + 1;
  impl_->field.assign(size_t(impl_->w) * impl_->h, 0.f);
  std::vector<char> occ(impl_->field.size(), 0);
  for (const auto& b : band)
    occ[size_t(int((b.y() - impl_->origin.y()) / res)) * impl_->w + int((b.x() - impl_->origin.x()) / res)] = 1;
  const int r = int(std::ceil(pad / res));
  for (int j = 0; j < impl_->h; ++j)
    for (int i = 0; i < impl_->w; ++i) {
      if (!occ[size_t(j) * impl_->w + i]) continue;
      for (int dj = -r; dj <= r; ++dj)
        for (int di = -r; di <= r; ++di) {
          const int ii = i + di, jj = j + dj;
          if (ii < 0 || jj < 0 || ii >= impl_->w || jj >= impl_->h) continue;
          const double d2 = (di * di + dj * dj) * res * res;
          float& f = impl_->field[size_t(jj) * impl_->w + ii];
          f = std::max(f, float(std::exp(-d2 / (2 * p_.field_sigma * p_.field_sigma))));
        }
    }
}

std::vector<Eigen::Vector3d> RelocSolver::global_peaks(const std::vector<Eigen::Vector3f>& scan, double x0, double y0,
                                                       double yaw0) const {
  // coarse exhaustive (x, y, yaw) search of the scan's height band against the map's likelihood field; returns
  // the best peaks (x, y, yaw) that are distinct from (x0, y0, yaw0) and from each other, best first
  std::vector<Eigen::Vector2d> pts;
  {
    std::vector<Eigen::Vector3f> b;
    for (const auto& q : scan)
      if (q.z() >= p_.band_zmin && q.z() <= p_.band_zmax) b.push_back(q);
    for (const auto& q : voxelize(b, float(p_.scan_2d_voxel))) pts.emplace_back(q.x(), q.y());
  }
  if (pts.empty() || impl_->field.empty()) return {};
  struct Cand { double s, x, y, yaw; };
  const double res = p_.grid_res, step = p_.search_step;
  const double xmax = impl_->origin.x() + impl_->w * res, ymax = impl_->origin.y() + impl_->h * res;
  const int nyaw = int(std::ceil(360.0 / p_.yaw_step_deg - 1e-9));
  constexpr size_t kPerYaw = 32;   // best cells kept per yaw (a second peak at the same yaw survives)
  std::vector<std::vector<Cand>> per(nyaw);
  // yaws are independent -> parallel; same resolution as before (a coarser grid missed real second peaks)
#pragma omp parallel for schedule(dynamic)
  for (int k = 0; k < nyaw; ++k) {
    const double yaw = k * p_.yaw_step_deg * M_PI / 180.0;
    const double c = std::cos(yaw), s = std::sin(yaw);
    std::vector<Eigen::Vector2d> rot(pts.size());
    for (size_t i = 0; i < pts.size(); ++i) rot[i] = {c * pts[i].x() - s * pts[i].y(), s * pts[i].x() + c * pts[i].y()};
    std::vector<Cand> local;
    for (double x = impl_->origin.x(); x < xmax; x += step)
      for (double y = impl_->origin.y(); y < ymax; y += step) {
        double sc = 0;
        for (const auto& q : rot) sc += impl_->at(x + q.x(), y + q.y(), res);
        local.push_back({sc / pts.size(), x, y, yaw});
      }
    const size_t keep = std::min(kPerYaw, local.size());
    std::partial_sort(local.begin(), local.begin() + keep, local.end(),
                      [](const Cand& a, const Cand& b) { return a.s > b.s; });
    local.resize(keep);
    per[k] = std::move(local);
  }
  std::vector<Cand> best;
  for (auto& v : per) best.insert(best.end(), v.begin(), v.end());
  std::sort(best.begin(), best.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });
  // final review I2b: well separated (>= peak_sep from the solution and from each other), so cells next to the
  // solution -- which GICP pulls back to it -- cannot use up the alt_candidates slots
  auto distinct = [&](double ax, double ay, double ayaw, double bx, double by, double byaw) {
    return std::hypot(ax - bx, ay - by) >= p_.peak_sep_m || std::abs(wrap(ayaw - byaw)) >= p_.peak_sep_deg * M_PI / 180.0;
  };
  std::vector<Eigen::Vector3d> out;
  for (const auto& b : best) {
    if (int(out.size()) >= p_.alt_candidates) break;
    if (!distinct(b.x, b.y, b.yaw, x0, y0, yaw0)) continue;
    bool far = true;
    for (const auto& o : out) far = far && distinct(b.x, b.y, b.yaw, o.x(), o.y(), o.z());
    if (far) out.emplace_back(b.x, b.y, b.yaw);
  }
  return out;
}

RelocSolver::~RelocSolver() = default;

RelocResult RelocSolver::solve(const std::vector<Eigen::Vector3f>& scan) const {
  const auto t0 = std::chrono::steady_clock::now();
  RelocResult r;
  auto done = [&](const char* reason) {
    r.reason = reason;
    r.accepted = r.reason == "ok";
    r.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return r;
  };
  if (int(scan.size()) < p_.min_points) return done("few_points");

  // 1. coarse: KISS-Matcher on the whole map, no initial guess
  kiss_matcher::KISSMatcher km{kiss_matcher::KISSMatcherConfig(p_.km_voxel)};
  const auto sol = km.estimate(scan, impl_->map_km);
  r.inliers = int(km.getNumFinalInliers());
  Eigen::Isometry3d T0 = Eigen::Isometry3d::Identity();
  T0.linear() = sol.rotation;
  T0.translation() = sol.translation;
  r.x = T0.translation().x(); r.y = T0.translation().y(); r.yaw = yaw_of(T0.linear());
  if (!sol.valid || r.inliers < p_.min_inliers) return done("few_inliers");

  // 2. fine: small_gicp GICP from the coarse pose
  auto [src, src_tree] = small_gicp::preprocess_points(scan, p_.gicp_downsample, 20, 4);
  small_gicp::RegistrationSetting s;
  s.type = small_gicp::RegistrationSetting::GICP;
  s.max_correspondence_distance = p_.gicp_max_corr;
  s.max_iterations = 50;
  s.num_threads = 4;
  auto fine = [&](const Eigen::Isometry3d& init) {
    return small_gicp::align(*impl_->map_cloud, *src, *impl_->map_tree, init, s);
  };
  const auto res = fine(T0);
  const Eigen::Isometry3d T = res.T_target_source;
  const Eigen::Matrix3d R = T.linear();
  r.x = T.translation().x(); r.y = T.translation().y(); r.z = T.translation().z();
  r.yaw = yaw_of(R);
  r.pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
  r.roll = std::atan2(R(2, 1), R(2, 2));
  if (!res.converged) return done("gicp_failed");
  const double max_rp = p_.max_roll_pitch_deg * M_PI / 180.0;
  if (std::abs(r.z) > p_.max_z || std::abs(r.roll) > max_rp || std::abs(r.pitch) > max_rp) return done("tilted");
  r.overlap = impl_->overlap(*src, T, p_.inlier_dist, p_.band_zmin);
  if (r.overlap < p_.min_overlap) return done("low_overlap");

  // 3. ambiguity -- impossible without the height band in the map or the scan: reject, never skip (review I2a)
  {
    int n = 0;
    for (const auto& q : scan) n += q.z() >= p_.band_zmin && q.z() <= p_.band_zmax;
    if (impl_->field.empty() || n < p_.min_band_points) return done("no_ambiguity_check");
  }
  // the best clearly different places of a global 2D search, refined in 3D; a distinct solution
  //    that fits about as well = reject (spec anti-goal: never accept a wrong place in a self-similar garage)
  for (const auto& c : global_peaks(scan, r.x, r.y, r.yaw)) {
    Eigen::Isometry3d S = Eigen::Isometry3d::Identity();
    S.linear() = Eigen::AngleAxisd(c.z(), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    S.translation() << c.x(), c.y(), r.z;
    const auto alt = fine(S);
    const Eigen::Isometry3d A = alt.T_target_source;
    const double dxy = (A.translation().head<2>() - T.translation().head<2>()).norm();
    const double dyaw = std::abs(wrap(yaw_of(A.linear()) - r.yaw));
    if (dxy <= p_.distinct_m && dyaw <= p_.distinct_deg * M_PI / 180.0) continue;   // came back to T
    r.second_overlap = std::max(r.second_overlap, impl_->overlap(*src, A, p_.inlier_dist, p_.band_zmin));
  }
  if (r.second_overlap >= r.overlap - p_.ambiguity_margin) return done("ambiguous");
  return done("ok");
}

}  // namespace superlio_loc_refine
