#include "hdl_signals.h"

#include <cmath>

namespace loc_trust_dora {

void HdlSignals::on_hdl_pose(double t, const std::string& status, std::optional<double> fitness, double std_xy,
                             double std_yaw_deg) {
  t_ = t;
  corrected_ = status == "CORRECTED";
  good_.push_back(corrected_ && fitness && std::isfinite(*fitness) && *fitness <= p_.max_fitness);
  while (static_cast<int>(good_.size()) > p_.match_window_n) good_.pop_front();
  std_xy_ = std_xy;
  std_yaw_rad_ = std_yaw_deg * M_PI / 180.0;
}

double HdlSignals::match_ratio() const {
  if (good_.empty()) return 0.0;
  int n = 0;
  for (bool g : good_) n += g;
  return static_cast<double>(n) / good_.size();
}

}  // namespace loc_trust_dora
