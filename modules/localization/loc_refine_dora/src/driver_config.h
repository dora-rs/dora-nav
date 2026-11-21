// loc_refine_dora parameters: the ROS loc_refine node's parameters (same names), read from a ROS-format parameter file
// (<node>: ros__parameters: {...}) or a flat YAML map. Unknown keys are ignored; missing keys keep the defaults.
#ifndef LOC_REFINE_DORA_DRIVER_CONFIG_H_
#define LOC_REFINE_DORA_DRIVER_CONFIG_H_

#include <cstddef>
#include <string>

#include "superlio_loc_refine/reloc_fsm.hpp"
#include "superlio_loc_refine/reloc_solver.hpp"

namespace loc_refine_dora {

struct DriverConfig {
  std::string map_pcd;
  double window_s = 1.0;          // stack this much of cloud_body per solve
  size_t min_points = 5000;       // data_ready: stacked points after the 5 cm voxel (not the solver's min_points)
  double min_range = 0.5;         // drop points closer than this (the robot's own body)
  double trust_stale_s = 1.0;     // a trust status older than this counts as "not ok"
  double max_scan_age_s = 0.5;    // never solve a frozen scan; the odom used to carry a result must be this fresh
  double max_carry_m = 1.0;       // plausible odom motion during one solve
  superlio_loc_refine::RelocParams reloc;   // solver_min_points -> reloc.min_points
  superlio_loc_refine::FsmParams fsm;
};

bool loadDriverConfig(const std::string& yaml_path, DriverConfig& out);

}  // namespace loc_refine_dora

#endif  // LOC_REFINE_DORA_DRIVER_CONFIG_H_
