// Sim2D -- a light 2D kinematic simulator for closed-loop navigation tests (Plan 7 design §4.4): unicycle model, a grid
// ray-cast laser, and a collision count. The world is the map's occupied cells (as points at the cell centres) minus
// the cells inside clear_polygons, plus boxes that exist between t_on and t_off. A collision step = a world point
// strictly inside the footprint. The scan is ray-cast from the sensor position and binned in the base_footprint frame
// with cloudToScan (same binning as the real cloud_to_scan node).
#pragma once

#include <array>
#include <chrono>
#include <deque>
#include <random>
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

// Host CLOCK_MONOTONIC in seconds (steady_clock is CLOCK_MONOTONIC on Linux): the clock of scan_sensor's stamp and
// odom's header.stamp_mono (docs/SENSOR_CONTRACT.md: the whole system's monotonic clock, not since the process start).
inline double monoNow() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// odom (nav modules P2, optional): wheel odometry as a chassis reports it (odom.wheel/v2). The reported speeds are
// v_true + N(0, sigma_v) and w_gain * w_true + N(0, sigma_w) (a tracked base over-reports turning: w_gain > 1); the
// pose integrates the reported speeds.
struct OdomConfig {
  bool enabled = false;                      // the JSON group "odom" is there
  double w_gain = 1.0, sigma_v = 0, sigma_w = 0;
  unsigned seed = 1;
};

class WheelOdom {
 public:
  explicit WheelOdom(OdomConfig cfg);
  void step(double dt, double v_true, double w_true);   // the exact arc of Sim2D::step, with the reported speeds
  nav_costmap::Pose2D pose() const { return pose_; }
  double v() const { return v_; }
  double w() const { return w_; }

 private:
  OdomConfig cfg_;
  nav_costmap::Pose2D pose_{};
  double v_ = 0, w_ = 0;
  std::mt19937 rng_;
  std::normal_distribution<double> n01_{0.0, 1.0};
};

struct ScanSensorConfig {
  bool enabled = false;                      // the JSON group "scan_sensor" is there
  std::array<double, 3> mount{0, 0, 0};      // x, y (m), yaw (rad) in base_footprint
  int n = 720;
  double range_min = 0.15, range_max = 12.0, noise_sigma = 0.0;
  double dropout = 0.0;                      // P3: a hit ray reads no return (+inf) with this probability, 0 <= p < 1
  int period_ticks = 2;
};

// One revolution of a 2D lidar in the sensor frame (scan.sensor/v1): ray i at angle_min + i * angle_increment, counter-
// clockwise from the sensor's +x, taken at stamp + i * time_increment (CLOCK_MONOTONIC s); no return = +inf.
struct SensorScan {
  double stamp = 0, scan_time = 0;
  float angle_min = 0, angle_increment = 0, time_increment = 0, range_min = 0, range_max = 0;
  std::vector<float> ranges;
};

// scan.sensor/v1, little-endian: f64 stamp, f64 scan_time, f32 angle_min, f32 angle_increment, f32 time_increment,
// f32 range_min, f32 range_max, u32 n, n x f32 ranges (40 + 4 n bytes)
std::string serializeScanSensor(const SensorScan& s);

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
  // Optional realism (both groups absent = the ideal sim, exactly as before). Calibrated values for a
  // real car: the scenario files in tools/conformance/scenarios/.
  // actuator: the base gets each command latency_s later; from rest it needs start_delay_s of a non-zero command
  // before it moves (also after every reversal: the speed goes through 0 first); |dv/dt| <= accel while speeding up,
  // <= decel while slowing down (0 = instant); the achieved speed is v_gain * the command. Ackermann only: the
  // steering angle moves at <= steer_rate rad/s (0 = instant) and, with steer_zero_at_stop, is commanded to 0 while
  // the command is v == 0 (as some Ackermann drivers do); a differential base keeps w / v of the command.
  struct Actuator {
    double latency_s = 0, start_delay_s = 0, accel = 0, decel = 0, steer_rate = 0, v_gain = 1.0;
    bool steer_zero_at_stop = false;
    bool active() const;  // any value away from the ideal default
  } actuator;
  // pose_error: the published pose (map_base) = truth + an AR(1) drift (stationary sigma drift_xy m per axis /
  // drift_yaw rad, time constant tau_s s, advanced only while the base moves: |v| / 0.1 m/s, at most 1) + white noise
  // (sigma white_xy / white_yaw) drawn per published pose; sim_state and collisions keep the truth. seed: the
  // generator's seed (the same seed and command sequence = the same error sequence).
  struct PoseError {
    double white_xy = 0, white_yaw = 0, drift_xy = 0, drift_yaw = 0, tau_s = 1.0;
    unsigned seed = 1;
    bool active() const;
  } pose_error;
  // self_points: fixed points of the robot's own body in base_footprint (x, y), added to every scan before the binning
  // (z inside the band), each left out of a scan with probability dropout (0 = always there) so their count flickers
  // like a car's rear edge seen by its front lidar (measured 2026-11-29: 1-6 points per scan behind the rear edge).
  // The scan's self_filter (ScanParams, rendered from obstacles.self_filter_margin) drops them like cloud_to_scan
  // does on the car. Draws from its own generator (seed pose_error.seed): the pose error sequence stays the same.
  struct SelfPoints {
    std::vector<std::array<double, 2>> points;
    double dropout = 0;
  } self_points;
  // scan_sensor (nav modules P2, optional; dropout P3): a 2D lidar in its own frame, scan.sensor/v1 (docs/SENSOR_CONTRACT.md), for
  // a localization module that runs in the loop. mount: x, y (m) and yaw (rad) of the sensor in base_footprint (the
  // profile's lidar2d instance); n rays over 360 deg from -pi, range_min / range_max (outside: +inf), Gaussian
  // range noise noise_sigma (own generator, seed pose_error.seed + 7), one scan every period_ticks ticks.
  ScanSensorConfig scan_sensor;
  OdomConfig odom;
};

// JSON: {"map_yaml", "start":[x,y,yaw_deg], "footprint":[[x,y]..], "sensor_xy":[x,y], "cmd_timeout_s", "dt",
//        "clear_polygons":[{"pose":[x,y,yaw_deg],"polygon":[[x,y]..]}] (polygon in that pose's frame),
//        "clear_discs":[{"x","y","r"}],
//        "boxes":[{"x","y","w","h","yaw_deg","t_on","t_off","trigger_dist"}], "scan":{ScanParams keys},
//        "kinematics":{"type":"differential"|"ackermann", "wheelbase":L, "max_steering_angle":rad} (absent = differential;
//        ackermann needs wheelbase > 0 and 0 < max_steering_angle < pi/2, else a load error naming the field),
//        "actuator":{"latency_s","start_delay_s","accel","decel","steer_rate","steer_zero_at_stop","v_gain"},
//        "pose_error":{"white_xy","white_yaw","drift_xy","drift_yaw","tau_s","seed"} (optional, every key optional;
//        an unknown key, a negative value, v_gain <= 0 or tau_s <= 0 is a load error),
//        "self_points":{"points":[[x,y]..] (required, >= 1), "dropout": 0 <= p < 1} (optional; unknown key = error)}
//        "scan" also takes "self_filter":[[x,y]..] (>= 3 vertices; the polygon cloud_to_scan drops points in)
//        "scan_sensor":{"mount":[x,y,yaw_deg] (required), "n", "range_min", "range_max", "noise_sigma", "period_ticks"}
//        (optional: present = enabled; unknown key, n < 1, range_min >= range_max or period_ticks < 1 = error)
//        "odom":{"w_gain", "sigma_v", "sigma_w", "seed"} (optional: present = enabled; unknown key, w_gain <= 0 or a
//        negative sigma = error)
bool loadSimConfig(const std::string& path, SimConfig& out, std::string& err);

class Sim2D {
 public:
  Sim2D(SimConfig cfg, const nav_costmap::OccupancyGrid& map);
  void setCmd(double t, double v, double w);
  void step(double t);  // integrate up to t with the last command (zero once it is older than cmd_timeout_s)
  nav_costmap::Pose2D pose() const { return pose_; }
  nav_costmap::Pose2D measuredPose();  // pose() + pose_error (== pose() without it); draws the white noise
  double steering() const { return delta_; }  // the steering angle of the actuator model (0 without it)
  double v() const { return v_; }
  double w() const { return w_; }
  nav_costmap::LaserScan scan(double t) const;
  // the scan_sensor ray-cast at the current pose: every ray at this one pose, so time_increment is 0 and stamp_mono is
  // that instant for all of them (a consumer that undoes the motion within a revolution has nothing to undo), and the
  // sweep takes no time: scan_time 0 (SENSOR_CONTRACT: the sweep's duration; a consumer ends it at stamp + scan_time)
  SensorScan scanSensor(double stamp_mono) const;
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
  std::deque<std::array<double, 3>> cmd_q_;  // (t, v, w) for actuator.latency_s
  double delta_ = 0, moving_req_since_ = -1, ex_ = 0, ey_ = 0, eyaw_ = 0;  // steering, start delay, drift
  std::mt19937 rng_;
  std::normal_distribution<double> n01_{0.0, 1.0};
  mutable std::mt19937 self_rng_;  // self_points dropout (scan() is const)
  mutable std::mt19937 sensor_rng_;  // scan_sensor range noise (scanSensor() is const)
  int collisions_ = 0;
  double min_clearance_ = 1e9, clearance_ = 1e9;
  std::vector<bool> box_on_, triggered_;
};

}  // namespace sim2d_dora
