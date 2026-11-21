#include "lio_health.h"

#include <cmath>

#include "loc_trust.h"

namespace loc_trust_dora {

LioHealth::LioHealth(LioParams p) : p_(p), max_jump_rad_(p.max_jump_deg * M_PI / 180.0) {}

void LioHealth::on_odom(double t, double x, double y, double yaw) {
  if (last_) {
    const auto& l = *last_;
    const double dyaw = std::abs(std::atan2(std::sin(yaw - l[3]), std::cos(yaw - l[3])));
    if (std::hypot(x - l[1], y - l[2]) > p_.max_jump_m || dyaw > max_jump_rad_) jump_t_ = t;
  }
  last_ = std::array<double, 4>{t, x, y, yaw};
}

void LioHealth::on_scan(double t) { scan_t_ = t; }

std::pair<int, std::string> LioHealth::status(double t) const {
  if (!last_) return {NOT_LOCALIZED, "no_odom"};
  if (t - (*last_)[0] > p_.stale_s) return {NOT_LOCALIZED, "stale"};
  if (jump_t_ && t - *jump_t_ < p_.recover_s - 1e-9) return {NOT_LOCALIZED, "jump"};
  if (p_.require_scan) {
    if (!scan_t_) return {NOT_LOCALIZED, "no_scan"};
    if (t - *scan_t_ > p_.scan_stale_s) return {NOT_LOCALIZED, "scan_stale"};
  }
  return {NORMAL, "ok"};
}

}  // namespace loc_trust_dora
