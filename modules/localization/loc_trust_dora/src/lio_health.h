// LioHealth: Super-LIO odometry freshness, pose jumps (an LIO restart moves the origin) and scan freshness as a
// 0 / 2 status -- line-by-line port of superlio_stack superlio_nav/lio_health.py. ROS-free.
#ifndef LOC_TRUST_DORA_LIO_HEALTH_H_
#define LOC_TRUST_DORA_LIO_HEALTH_H_

#include <array>
#include <optional>
#include <string>
#include <utility>

namespace loc_trust_dora {

struct LioParams {   // names and defaults as LioHealth.__init__ (the ROS node sets require_scan true)
  double stale_s = 0.5, max_jump_m = 0.3, max_jump_deg = 15.0, recover_s = 3.0;
  bool require_scan = false;
  double scan_stale_s = 0.5;
};

class LioHealth {
 public:
  explicit LioHealth(LioParams p = {});
  void on_odom(double t, double x, double y, double yaw);
  void on_scan(double t);
  std::pair<int, std::string> status(double t) const;

 private:
  LioParams p_;
  double max_jump_rad_;
  std::optional<std::array<double, 4>> last_;   // (t, x, y, yaw)
  std::optional<double> jump_t_, scan_t_;
};

}  // namespace loc_trust_dora

#endif  // LOC_TRUST_DORA_LIO_HEALTH_H_
