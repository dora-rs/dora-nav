// HdlSignals (Plan 7 M3): hdl_localization's per-scan pose fields -> LocTrust's mcl_3dl-style inputs.
//   mcl_status  = 0 if the latest pose is CORRECTED (scan matched), else 2
//   match_ratio = share of the last match_window_n poses that are CORRECTED with fitness <= max_fitness
//                 (no fitness counts as not matched)
//   std_xy / std_yaw = the UKF standard deviations hdl reports (std_xy, std_yaw_deg)
#ifndef LOC_TRUST_DORA_HDL_SIGNALS_H_
#define LOC_TRUST_DORA_HDL_SIGNALS_H_

#include <deque>
#include <optional>
#include <string>

namespace loc_trust_dora {

struct HdlSignalParams {
  double max_fitness = 0.05;
  int match_window_n = 10;
};

class HdlSignals {
 public:
  explicit HdlSignals(HdlSignalParams p = {}) : p_(p) {}
  void on_hdl_pose(double t, const std::string& status, std::optional<double> fitness, double std_xy, double std_yaw_deg);
  int mcl_status() const { return corrected_ ? 0 : 2; }
  double match_ratio() const;
  double std_xy() const { return std_xy_; }
  double std_yaw_rad() const { return std_yaw_rad_; }
  double last_t() const { return t_; }

 private:
  HdlSignalParams p_;
  std::deque<bool> good_;
  bool corrected_ = false;
  double std_xy_ = 0, std_yaw_rad_ = 0, t_ = -1;
};

}  // namespace loc_trust_dora

#endif  // LOC_TRUST_DORA_HDL_SIGNALS_H_
