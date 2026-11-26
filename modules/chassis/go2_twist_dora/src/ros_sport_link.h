// RosSportLink -- SportLink over rclcpp (ROS Humble, rmw_cyclonedds_cpp) inside the Dora node process.
// The rclcpp side only receives and publishes: callbacks store the latest reports under a mutex, the Dora loop reads
// them (feedback()) and publishes from its own thread; every safety decision is Go2Core's, in the Dora loop.
#pragma once

#include <chrono>
#include <memory>
#include <string>

#include "sport_link.h"

namespace go2_twist {

class RosSportLink : public SportLink {
 public:
  explicit RosSportLink(std::chrono::steady_clock::time_point t0);
  ~RosSportLink() override;

  // Sets the process environment rmw reads (RMW_IMPLEMENTATION, CYCLONEDDS_URI = file://<cyclonedds_config>; unsets
  // ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY so the config is the only description of the link). Call before any other
  // thread exists. cyclonedds_config must be an absolute path.
  static void prepareEnvironment(const std::string& cyclonedds_config);

  // Starts the ROS thread (rclcpp context on domain_id, the node, its publisher and subscriptions, then spinning).
  // Returns at once; until the publisher exists sendMove / sendStopMove are dropped (counted) and feedback() is empty.
  void start(int domain_id);
  // Waits up to `linger_s` (the last requests leave the socket), stops spinning, joins, shuts the context down.
  void stop(double linger_s = 0.05);

  bool up() const;            // the publisher exists
  std::string error() const;  // non-empty when the ROS side failed to start
  unsigned long dropped() const;

  void sendMove(double vx, double vy, double wz) override;
  void sendStopMove() override;
  Feedback feedback() override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace go2_twist
