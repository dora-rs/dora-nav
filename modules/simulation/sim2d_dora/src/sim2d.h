// Sim2D -- a light 2D kinematic simulator for closed-loop navigation tests (Plan 7 design §4.4): unicycle model, a grid
// ray-cast laser, and a collision count. The world is the map's occupied cells (as points at the cell centres) minus
// the cells inside clear_polygons, plus boxes that exist between t_on and t_off. A collision step = a world point
// strictly inside the footprint. The scan is ray-cast from the sensor position and binned in the base_footprint frame
// with cloudToScan (same binning as the real cloud_to_scan node).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "cloud_to_scan.h"
#include "footprint.h"
#include "laser_scan.h"
#include "occupancy_grid.h"
#include "pose2d.h"

namespace sim2d_dora {

// centre, size, yaw (rad); exists for t_on <= t < t_off and, with trigger_dist > 0, only from the first moment the
// robot (base_footprint) comes closer than trigger_dist to its centre (a box that "appears" in front of the robot)
struct Box { double x = 0, y = 0, w = 0, h = 0, yaw = 0, t_on = 0, t_off = 1e18, trigger_dist = 0; };

struct SimConfig {
  std::string map_yaml;
  std::vector<std::vector<std::array<double, 2>>> clear_polygons;  // world frame; cells overlapping them are removed
  std::vector<std::array<double, 3>> clear_discs;                  // {x, y, r}; cells overlapping them are removed
  std::vector<Box> boxes;
  nav_costmap::Pose2D start;
  double cmd_timeout_s = 0.5, dt = 0.05;
  std::vector<std::array<double, 2>> footprint;
  std::array<double, 2> sensor_xy = {0.03, 0.0};
  nav_costmap::ScanParams scan;
  // "differential" (default: unicycle) or "ackermann" (bicycle model: steering angle from (v, w), clamped, no turn in place)
  struct Kinematics { std::string type = "differential"; double wheelbase = 0, max_steering_angle = 0; } kinematics;
};

// JSON: {"map_yaml", "start":[x,y,yaw_deg], "footprint":[[x,y]..], "sensor_xy":[x,y], "cmd_timeout_s", "dt",
//        "clear_polygons":[{"pose":[x,y,yaw_deg],"polygon":[[x,y]..]}] (polygon in that pose's frame),
//        "clear_discs":[{"x","y","r"}],
//        "boxes":[{"x","y","w","h","yaw_deg","t_on","t_off","trigger_dist"}], "scan":{ScanParams keys},
//        "kinematics":{"type":"differential"|"ackermann", "wheelbase":L, "max_steering_angle":rad} (absent = differential;
//        ackermann needs wheelbase > 0 and 0 < max_steering_angle < pi/2, else a load error naming the field)}
bool loadSimConfig(const std::string& path, SimConfig& out, std::string& err);

class Sim2D {
 public:
  Sim2D(SimConfig cfg, const nav_costmap::OccupancyGrid& map);
  void setCmd(double t, double v, double w);
  void step(double t);  // integrate up to t with the last command (zero once it is older than cmd_timeout_s)
  nav_costmap::Pose2D pose() const { return pose_; }
  double v() const { return v_; }
  double w() const { return w_; }
  nav_costmap::LaserScan scan(double t) const;
  int collisions() const { return collisions_; }
  double minClearance() const { return min_clearance_; }  // running minimum over all steps
  double clearance() const { return clearance_; }         // at the last step

 private:
  bool worldCell(int cx, int cy) const;
  void refreshBoxes(double t);
  void checkCollision();
  SimConfig cfg_;
  nav_costmap::OccupancyGrid grid_;  // geometry of the world grid
  std::vector<uint8_t> static_, box_;
  nav_costmap::Footprint fp_;
  nav_costmap::Pose2D pose_;
  double v_ = 0, w_ = 0, cmd_v_ = 0, cmd_w_ = 0, cmd_t_ = -1e18, last_t_ = 0;
  bool started_ = false;
  int collisions_ = 0;
  double min_clearance_ = 1e9, clearance_ = 1e9;
  std::vector<bool> box_on_, triggered_;
};

}  // namespace sim2d_dora
