// Plan 5c Task 6: offline RelocSolver bench on saved scans (loc_refine dump_dir), with fault injection.
//   reloc_bench <map.pcd> [--set key=value]... [--keep-sector DEG] [--add-box X Y Z SX SY SZ]
//               [--remove-radius X Y R] <scan.pcd>...
// Scans are in base_footprint. One JSON line per scan on stdout. --set overrides RelocParams fields (permissive
// values let every stage run, so the gates can be calibrated from the printed inliers / overlap / second_overlap).
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include "superlio_loc_refine/reloc_solver.hpp"

using superlio_loc_refine::RelocParams;
using superlio_loc_refine::RelocSolver;
using Pts = std::vector<Eigen::Vector3f>;

static bool load(const std::string& f, Pts& out) {
  pcl::PointCloud<pcl::PointXYZ> c;
  if (pcl::io::loadPCDFile(f, c) != 0) return false;
  for (const auto& p : c) if (std::isfinite(p.x)) out.emplace_back(p.x, p.y, p.z);
  return true;
}

static bool set_param(RelocParams& p, const std::string& kv) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  const double v = std::atof(kv.c_str() + eq + 1);
  std::map<std::string, double*> d{{"gicp_downsample", &p.gicp_downsample}, {"gicp_max_corr", &p.gicp_max_corr},
      {"inlier_dist", &p.inlier_dist}, {"min_overlap", &p.min_overlap}, {"max_z", &p.max_z},
      {"max_roll_pitch_deg", &p.max_roll_pitch_deg}, {"ambiguity_margin", &p.ambiguity_margin},
      {"distinct_m", &p.distinct_m}, {"distinct_deg", &p.distinct_deg}, {"grid_res", &p.grid_res},
      {"field_sigma", &p.field_sigma}, {"search_step", &p.search_step}, {"yaw_step_deg", &p.yaw_step_deg},
      {"band_zmin", &p.band_zmin}, {"band_zmax", &p.band_zmax}, {"scan_2d_voxel", &p.scan_2d_voxel}};
  if (d.count(k)) { *d[k] = v; return true; }
  if (k == "km_voxel") { p.km_voxel = float(v); return true; }
  if (k == "min_inliers") { p.min_inliers = int(v); return true; }
  if (k == "min_points") { p.min_points = int(v); return true; }
  if (k == "alt_candidates") { p.alt_candidates = int(v); return true; }
  return false;
}

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: reloc_bench <map.pcd> [--set k=v]... [--keep-sector DEG] [--add-box X Y Z SX SY SZ] "
                         "[--remove-radius X Y R] <scan.pcd>...\n");
    return 2;
  }
  RelocParams p;
  double sector = -1, rx = 0, ry = 0, rr = -1;
  std::vector<double> box;
  std::vector<std::string> scans;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--set" && i + 1 < argc) {
      if (!set_param(p, argv[++i])) { std::fprintf(stderr, "unknown param %s\n", argv[i]); return 2; }
    } else if (a == "--keep-sector" && i + 1 < argc) {
      sector = std::atof(argv[++i]);
    } else if (a == "--add-box" && i + 6 < argc) {
      for (int k = 0; k < 6; ++k) box.push_back(std::atof(argv[++i]));
    } else if (a == "--remove-radius" && i + 3 < argc) {
      rx = std::atof(argv[++i]); ry = std::atof(argv[++i]); rr = std::atof(argv[++i]);
    } else {
      scans.push_back(a);
    }
  }
  Pts map;
  if (!load(argv[1], map)) { std::fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
  const RelocSolver solver(map, p);
  for (const auto& f : scans) {
    Pts in, scan;
    if (!load(f, in)) { std::printf("{\"file\": \"%s\", \"error\": \"unreadable\"}\n", f.c_str()); continue; }
    for (const auto& q : in) {
      if (sector > 0 && std::abs(std::atan2(q.y(), q.x())) > sector * M_PI / 360.0) continue;
      if (rr > 0 && std::hypot(q.x() - rx, q.y() - ry) < rr) continue;
      scan.push_back(q);
    }
    if (box.size() == 6) {   // box: centre (x, y), bottom z, size (sx, sy, sz); 5 cm surface points
      const double s = 0.05, x0 = box[0] - box[3] / 2, y0 = box[1] - box[4] / 2, z0 = box[2];
      for (double a = 0; a <= box[3] + 1e-9; a += s)
        for (double c = 0; c <= box[5] + 1e-9; c += s) {
          scan.emplace_back(x0 + a, y0, z0 + c); scan.emplace_back(x0 + a, y0 + box[4], z0 + c);
        }
      for (double b = 0; b <= box[4] + 1e-9; b += s)
        for (double c = 0; c <= box[5] + 1e-9; c += s) {
          scan.emplace_back(x0, y0 + b, z0 + c); scan.emplace_back(x0 + box[3], y0 + b, z0 + c);
        }
      for (double a = 0; a <= box[3] + 1e-9; a += s)
        for (double b = 0; b <= box[4] + 1e-9; b += s) scan.emplace_back(x0 + a, y0 + b, z0 + box[5]);
    }
    const auto r = solver.solve(scan);
    std::printf("{\"file\": \"%s\", \"points\": %zu, \"accepted\": %s, \"reason\": \"%s\", \"x\": %.4f, \"y\": %.4f, "
                "\"yaw\": %.5f, \"z\": %.4f, \"roll\": %.5f, \"pitch\": %.5f, \"inliers\": %d, \"overlap\": %.4f, "
                "\"second_overlap\": %.4f, \"ms\": %.1f}\n",
                f.c_str(), scan.size(), r.accepted ? "true" : "false", r.reason.c_str(), r.x, r.y, r.yaw, r.z, r.roll,
                r.pitch, r.inliers, r.overlap, r.second_overlap, r.ms);
    std::fflush(stdout);
  }
  return 0;
}
