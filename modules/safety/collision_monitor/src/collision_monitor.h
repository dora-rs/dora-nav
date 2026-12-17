#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "footprint.h"
#include "laser_scan.h"

namespace collision_monitor {

enum class ZoneAction { Stop, Slowdown, Approach };
enum class ShapeType { Polygon, Circle };

struct ZoneConfig {
  std::string name;
  ZoneAction action = ZoneAction::Stop;
  ShapeType shape = ShapeType::Polygon;
  std::vector<std::array<double, 2>> polygon;
  double radius = 0.0;
  int min_points = 4;
  double slowdown_ratio = 0.5;
  double time_before_collision_s = 1.0;
  double simulation_time_step_s = 0.1;
};

struct MonitorParams {
  bool enabled = false;
  double scan_timeout_s = 1.0;
  double min_range_m = 0.15;
  double max_range_m = 8.0;
  std::vector<std::array<double, 2>> self_filter;
  std::vector<ZoneConfig> zones;
};

struct MonitorResult {
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  bool stopped = false;
  bool slowed = false;
  double speed_scale = 1.0;
  std::string active_zone;
  std::string reason;
};

bool validateParams(const MonitorParams& p, std::string& err);

class CollisionMonitor {
 public:
  explicit CollisionMonitor(MonitorParams p = {});

  void onScan(double t, const nav_costmap::LaserScan& scan);
  MonitorResult evaluate(double t, double vx, double vy, double wz) const;
  const MonitorParams& params() const { return p_; }

 private:
  struct CompiledZone {
    ZoneConfig cfg;
    std::optional<nav_costmap::Footprint> footprint;
  };

  MonitorParams p_;
  std::optional<nav_costmap::Footprint> self_filter_;
  std::vector<CompiledZone> compiled_zones_;
  std::vector<std::array<double, 2>> points_;
  std::optional<double> last_scan_t_;
};

}  // namespace collision_monitor
