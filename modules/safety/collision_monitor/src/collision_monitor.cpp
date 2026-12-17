#include "collision_monitor.h"

#include <algorithm>
#include <cmath>

namespace collision_monitor {

namespace {

bool isFinitePolygon(const std::vector<std::array<double, 2>>& poly) {
  for (const auto& pt : poly) {
    if (!std::isfinite(pt[0]) || !std::isfinite(pt[1])) {
      return false;
    }
  }
  return true;
}

int countPointsAtOrigin(const std::vector<std::array<double, 2>>& pts,
                        const ZoneConfig& cfg,
                        const std::optional<nav_costmap::Footprint>& fp) {
  int cnt = 0;
  if (cfg.shape == ShapeType::Polygon) {
    if (!fp.has_value()) return 0;
    for (const auto& pt : pts) {
      if (fp->containsLocal(pt[0], pt[1])) {
        if (++cnt >= cfg.min_points) return cnt;
      }
    }
  } else {
    const double r2 = cfg.radius * cfg.radius;
    for (const auto& pt : pts) {
      if (pt[0] * pt[0] + pt[1] * pt[1] <= r2) {
        if (++cnt >= cfg.min_points) return cnt;
      }
    }
  }
  return cnt;
}

int countPointsAtPose(const std::vector<std::array<double, 2>>& pts,
                      const ZoneConfig& cfg,
                      const std::optional<nav_costmap::Footprint>& fp,
                      const nav_costmap::Pose2D& pose) {
  int cnt = 0;
  if (cfg.shape == ShapeType::Polygon) {
    if (!fp.has_value()) return 0;
    for (const auto& pt : pts) {
      if (fp->contains(pose, pt[0], pt[1])) {
        if (++cnt >= cfg.min_points) return cnt;
      }
    }
  } else {
    const double r2 = cfg.radius * cfg.radius;
    for (const auto& pt : pts) {
      const double dx = pt[0] - pose.x;
      const double dy = pt[1] - pose.y;
      if (dx * dx + dy * dy <= r2) {
        if (++cnt >= cfg.min_points) return cnt;
      }
    }
  }
  return cnt;
}

}  // namespace

bool validateParams(const MonitorParams& p, std::string& err) {
  if (!std::isfinite(p.scan_timeout_s) || p.scan_timeout_s < 0.0) {
    err = "collision_monitor.scan_timeout_s must be finite and >= 0";
    return false;
  }
  if (!std::isfinite(p.min_range_m) || p.min_range_m < 0.0) {
    err = "collision_monitor.min_range_m must be finite and >= 0";
    return false;
  }
  if (!std::isfinite(p.max_range_m) || p.max_range_m <= p.min_range_m) {
    err = "collision_monitor.max_range_m must be finite and > min_range_m";
    return false;
  }
  if (!p.self_filter.empty()) {
    if (p.self_filter.size() < 3 || !isFinitePolygon(p.self_filter)) {
      err = "collision_monitor.self_filter must be empty or have >= 3 finite vertices";
      return false;
    }
  }

  for (size_t i = 0; i < p.zones.size(); ++i) {
    const auto& z = p.zones[i];
    if (z.name.empty()) {
      err = "collision_monitor.zones[" + std::to_string(i) + "].name must be non-empty";
      return false;
    }
    if (z.min_points < 1) {
      err = "collision_monitor.zones[" + z.name + "].min_points must be >= 1";
      return false;
    }
    if (z.shape == ShapeType::Polygon) {
      if (z.polygon.size() < 3 || !isFinitePolygon(z.polygon)) {
        err = "collision_monitor.zones[" + z.name + "].polygon must have >= 3 finite vertices";
        return false;
      }
    } else {
      if (!std::isfinite(z.radius) || z.radius <= 0.0) {
        err = "collision_monitor.zones[" + z.name + "].radius must be finite and > 0";
        return false;
      }
    }
    if (z.action == ZoneAction::Slowdown) {
      if (!std::isfinite(z.slowdown_ratio) || z.slowdown_ratio <= 0.0 ||
          z.slowdown_ratio >= 1.0) {
        err = "collision_monitor.zones[" + z.name + "].slowdown_ratio must be in (0, 1)";
        return false;
      }
    } else if (z.action == ZoneAction::Approach) {
      if (!std::isfinite(z.time_before_collision_s) ||
          z.time_before_collision_s < 1e-3) {
        err = "collision_monitor.zones[" + z.name +
              "].time_before_collision_s must be >= 0.001";
        return false;
      }
      if (!std::isfinite(z.simulation_time_step_s) ||
          z.simulation_time_step_s < 1e-3) {
        err = "collision_monitor.zones[" + z.name +
              "].simulation_time_step_s must be >= 0.001";
        return false;
      }
      if (std::ceil(z.time_before_collision_s / z.simulation_time_step_s) >
          1000.0) {
        err = "collision_monitor.zones[" + z.name +
              "] approach simulation steps (time_before_collision_s / "
              "simulation_time_step_s) must be <= 1000";
        return false;
      }
    }
  }
  return true;
}

CollisionMonitor::CollisionMonitor(MonitorParams p) : p_(std::move(p)) {
  if (p_.self_filter.size() >= 3) {
    self_filter_.emplace(p_.self_filter);
  }
  compiled_zones_.reserve(p_.zones.size());
  for (const auto& z : p_.zones) {
    CompiledZone cz;
    cz.cfg = z;
    if (z.shape == ShapeType::Polygon && z.polygon.size() >= 3) {
      cz.footprint.emplace(z.polygon);
    }
    compiled_zones_.push_back(std::move(cz));
  }
}

void CollisionMonitor::onScan(double t, const nav_costmap::LaserScan& scan) {
  if (!std::isfinite(t) || !std::isfinite(scan.angle_min) ||
      !std::isfinite(scan.angle_increment) || !std::isfinite(scan.range_min) ||
      !std::isfinite(scan.range_max) || scan.range_min > scan.range_max) {
    return;
  }
  const auto raw = nav_costmap::scanToPoints(scan);
  points_.clear();
  points_.reserve(raw.size());
  const double min_r2 = p_.min_range_m * p_.min_range_m;
  const double max_r2 = p_.max_range_m * p_.max_range_m;

  for (const auto& pt : raw) {
    if (!std::isfinite(pt[0]) || !std::isfinite(pt[1])) {
      continue;
    }
    const double r2 = pt[0] * pt[0] + pt[1] * pt[1];
    if (!std::isfinite(r2) || r2 < min_r2 || r2 > max_r2) {
      continue;
    }
    if (self_filter_.has_value() && self_filter_->containsLocal(pt[0], pt[1])) {
      continue;
    }
    points_.push_back(pt);
  }
  last_scan_t_ = t;
}

MonitorResult CollisionMonitor::evaluate(double t, double vx, double vy,
                                         double wz) const {
  MonitorResult res;
  res.vx = vx;
  res.vy = vy;
  res.wz = wz;
  res.reason = "ok";

  if (!p_.enabled) {
    return res;
  }

  if (!std::isfinite(t) || !std::isfinite(vx) || !std::isfinite(vy) ||
      !std::isfinite(wz)) {
    res.vx = 0.0;
    res.vy = 0.0;
    res.wz = 0.0;
    res.stopped = true;
    res.speed_scale = 0.0;
    res.active_zone = "invalid_input";
    res.reason = "invalid_input";
    return res;
  }

  if (p_.scan_timeout_s > 0.0) {
    if (!last_scan_t_.has_value()) {
      res.vx = 0.0;
      res.vy = 0.0;
      res.wz = 0.0;
      res.stopped = true;
      res.speed_scale = 0.0;
      res.active_zone = "no_scan";
      res.reason = "no_scan";
      return res;
    }
    if ((t - *last_scan_t_) > p_.scan_timeout_s) {
      res.vx = 0.0;
      res.vy = 0.0;
      res.wz = 0.0;
      res.stopped = true;
      res.speed_scale = 0.0;
      res.active_zone = "stale_scan";
      res.reason = "stale_scan";
      return res;
    }
  }

  double best_scale = 1.0;
  int best_prio = 0;  // Stop(3) > Approach(2) > Slowdown(1) > None(0)
  bool best_stopped = false;
  bool best_slowed = false;
  std::string best_zone;
  std::string best_reason = "ok";

  auto consider = [&](double scale, int prio, bool stopped, bool slowed,
                      const std::string& zone, const std::string& reason) {
    if (scale < best_scale - 1e-12 ||
        (std::abs(scale - best_scale) <= 1e-12 && prio > best_prio)) {
      best_scale = scale;
      best_prio = prio;
      best_stopped = stopped;
      best_slowed = slowed;
      best_zone = zone;
      best_reason = reason;
    }
  };

  for (const auto& cz : compiled_zones_) {
    const auto& cfg = cz.cfg;
    if (cfg.action == ZoneAction::Stop) {
      if (countPointsAtOrigin(points_, cfg, cz.footprint) >= cfg.min_points) {
        consider(0.0, 3, true, false, cfg.name, "collision_stop:" + cfg.name);
      }
    } else if (cfg.action == ZoneAction::Slowdown) {
      if (countPointsAtOrigin(points_, cfg, cz.footprint) >= cfg.min_points) {
        consider(cfg.slowdown_ratio, 1, false, true, cfg.name,
                 "collision_slow:" + cfg.name);
      }
    } else if (cfg.action == ZoneAction::Approach) {
      if (std::abs(vx) < 1e-4 && std::abs(vy) < 1e-4 && std::abs(wz) < 1e-4) {
        continue;
      }
      double x = 0.0;
      double y = 0.0;
      double theta = 0.0;
      double t_sim = 0.0;
      const double T = cfg.time_before_collision_s;
      const double dt = cfg.simulation_time_step_s;
      constexpr int kMaxApproachSteps = 1000;
      int step_count = 0;
      while (t_sim < T - 1e-9 && dt > 0.0 && step_count++ < kMaxApproachSteps) {
        const double step_dt = std::min(dt, T - t_sim);
        const double theta_mid = theta + 0.5 * wz * step_dt;
        const double c = std::cos(theta_mid);
        const double s = std::sin(theta_mid);
        x += (vx * c - vy * s) * step_dt;
        y += (vx * s + vy * c) * step_dt;
        theta += wz * step_dt;
        if (countPointsAtPose(points_, cfg, cz.footprint, {x, y, theta}) >=
            cfg.min_points) {
          const double scale = std::clamp(t_sim / T, 0.0, 1.0);
          consider(scale, 2, scale <= 0.0, scale > 0.0 && scale < 1.0, cfg.name,
                   "collision_approach:" + cfg.name);
          break;
        }
        t_sim += step_dt;
      }
    }
  }

  res.speed_scale = best_scale;
  res.stopped = best_stopped;
  res.slowed = best_slowed;
  res.active_zone = best_zone;
  res.reason = best_reason;
  if (best_stopped) {
    res.vx = 0.0;
    res.vy = 0.0;
    res.wz = 0.0;
  } else {
    res.vx = vx * best_scale;
    res.vy = vy * best_scale;
    res.wz = wz * best_scale;
  }
  return res;
}

}  // namespace collision_monitor
