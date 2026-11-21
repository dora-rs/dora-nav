// Plan 5c (spec §4.1): global relocalization of one accumulated scan on the saved map.
// KISS-Matcher (FPFH + ROBIN + GNC, no initial guess) -> small_gicp GICP -> acceptance gates.
// ROS-free; the loc_refine node and the reloc_bench CLI both use it.
#pragma once
#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <vector>

namespace superlio_loc_refine {

struct RelocParams {
  int min_points = 500;               // scan points (after the caller's accumulation) below this: "few_points"
  float km_voxel = 0.3f;              // KISS-Matcher voxel (m)
  int min_inliers = 10;               // KISS-Matcher final (translation) inliers (start value; Task 6 calibrates)
  double gicp_downsample = 0.1;       // small_gicp voxel for scan and map (m)
  double gicp_max_corr = 0.5;         // small_gicp max correspondence distance (m)
  double inlier_dist = 0.10;          // overlap: non-floor scan point (z >= band_zmin) within this of the map
  double min_overlap = 0.6;           // fraction of scan points
  double max_z = 0.15, max_roll_pitch_deg = 3.0;
  double ambiguity_margin = 0.10;     // reject if a clearly different solution reaches overlap >= best - margin
  double distinct_m = 0.3, distinct_deg = 10.0;   // "clearly different" (= the false-acceptance bound)
  // ambiguity candidates: a coarse global 2D correlative search (likelihood field of the map's wall band)
  // over the whole map; its best peaks distinct from the solution are refined with small_gicp
  int alt_candidates = 6;             // refine this many well-separated peaks (final review I2b: was 4)
  double peak_sep_m = 1.0, peak_sep_deg = 30.0;   // candidates this far from the solution and from each other
  int min_band_points = 100;          // scan points in the height band needed to run the ambiguity search
  double grid_res = 0.1;              // likelihood-field cell (m)
  double field_sigma = 0.15;          // likelihood = exp(-d^2 / 2 sigma^2)
  double search_step = 0.2;           // translation step of the global search (m)
  double yaw_step_deg = 5.0;
  double band_zmin = 0.2, band_zmax = 2.0;   // height band (base / map frame, floor ~ 0) used in 2D
  double scan_2d_voxel = 0.2;         // scan points used by the global search
};

struct RelocResult {
  bool accepted = false;
  std::string reason;                 // ok | few_points | few_inliers | gicp_failed | tilted | low_overlap |
                                      // no_ambiguity_check | ambiguous
  double x = 0, y = 0, yaw = 0;       // map->base_footprint (filled whenever computed, for diagnostics)
  double z = 0, roll = 0, pitch = 0;
  int inliers = 0;
  double overlap = 0, second_overlap = 0;
  double ms = 0;
};

class RelocSolver {
 public:
  RelocSolver(std::vector<Eigen::Vector3f> map_points, RelocParams p);
  ~RelocSolver();
  RelocResult solve(const std::vector<Eigen::Vector3f>& scan_in_base) const;
  const RelocParams& params() const { return p_; }
  // coarse global (x, y, yaw) peaks distinct from the given pose, best first (the ambiguity candidates)
  std::vector<Eigen::Vector3d> global_peaks(const std::vector<Eigen::Vector3f>& scan_in_base, double x, double y,
                                            double yaw) const;

 private:
  struct Impl;
  RelocParams p_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace superlio_loc_refine
