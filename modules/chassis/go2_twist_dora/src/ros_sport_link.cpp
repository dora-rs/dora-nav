// RosSportLink -- see ros_sport_link.h. Topics, types and QoS: ~/Public/go2_project/docs/go2-hardware-link-brief.md §3.
#include "ros_sport_link.h"

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <thread>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <unitree_api/msg/request.hpp>
#include <unitree_go/msg/low_state.hpp>
#include <unitree_go/msg/sport_mode_state.hpp>
#include <unitree_go/msg/wireless_controller.hpp>

namespace go2_twist {

struct RosSportLink::Impl {
  std::chrono::steady_clock::time_point t0;
  mutable std::mutex mu;              // fb, err
  Feedback fb;
  std::string err;
  std::atomic<bool> up{false}, stopping{false};
  std::atomic<unsigned long> dropped{0};
  rclcpp::Context::SharedPtr ctx;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr pub;   // set once before `up`, then read-only
  rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr sub_sport;
  rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr sub_low;
  rclcpp::Subscription<unitree_go::msg::WirelessController>::SharedPtr sub_rc;
  std::thread th;

  double now() const { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); }

  void run(int domain_id) {
    try {
      ctx = std::make_shared<rclcpp::Context>();
      rclcpp::InitOptions io;
      io.set_domain_id(static_cast<size_t>(domain_id));
      // no rclcpp signal handlers (this is a private context; the Dora loop handles SIGTERM / SIGINT and must still
      // publish StopMove after them), no log files or /rosout
      const char* argv[] = {"go2_twist_dora_node", "--ros-args", "--disable-rosout-logs", "--disable-external-lib-logs"};
      ctx->init(4, argv, io);
      rclcpp::NodeOptions no;
      no.context(ctx).enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
      node = std::make_shared<rclcpp::Node>("go2_twist_dora", no);
      // the Go2's motion service reads best-effort, volatile, keep-last 1: a matching writer that never blocks
      pub = node->create_publisher<unitree_api::msg::Request>(
          "/api/sport/request", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile());
      // the Go2 writes these reliable, volatile; a best-effort reader matches and never back-pressures the robot
      const auto in = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort().durability_volatile();
      sub_sport = node->create_subscription<unitree_go::msg::SportModeState>(
          "/lf/sportmodestate", in, [this](const unitree_go::msg::SportModeState& m) {
            const double t = now();
            std::lock_guard<std::mutex> lk(mu);
            fb.sport_t = t;
            fb.error_code = m.error_code; fb.mode = m.mode; fb.gait_type = m.gait_type;
            fb.body_height = m.body_height; fb.yaw_speed = m.yaw_speed;
            for (int i = 0; i < 3; ++i) { fb.position[i] = m.position[i]; fb.velocity[i] = m.velocity[i]; }
            for (int i = 0; i < 4; ++i) fb.quat_wxyz[i] = m.imu_state.quaternion[i];
          });
      sub_low = node->create_subscription<unitree_go::msg::LowState>(
          "/lf/lowstate", in, [this](const unitree_go::msg::LowState& m) {
            const double t = now();
            std::lock_guard<std::mutex> lk(mu);
            fb.low_t = t; fb.soc = m.bms_state.soc;
          });
      sub_rc = node->create_subscription<unitree_go::msg::WirelessController>(
          "/wirelesscontroller", in, [this](const unitree_go::msg::WirelessController& m) {
            const double t = now();
            std::lock_guard<std::mutex> lk(mu);
            fb.rc_t = t;
            fb.rc_sticks[0] = m.lx; fb.rc_sticks[1] = m.ly; fb.rc_sticks[2] = m.rx; fb.rc_sticks[3] = m.ry;
            fb.rc_keys = m.keys;
          });
      rclcpp::ExecutorOptions eo;
      eo.context = ctx;
      rclcpp::executors::SingleThreadedExecutor exec(eo);
      exec.add_node(node);
      up.store(true, std::memory_order_release);
      while (!stopping.load() && rclcpp::ok(ctx)) exec.spin_once(std::chrono::milliseconds(50));
      exec.remove_node(node);
    } catch (const std::exception& e) {
      std::lock_guard<std::mutex> lk(mu);
      err = e.what();
      std::cerr << "[go2_twist] ROS side failed: " << e.what() << std::endl;
    }
  }

  void publish(int64_t api_id, const std::string& parameter) {
    if (!up.load(std::memory_order_acquire)) { ++dropped; return; }
    unitree_api::msg::Request r;
    r.header.identity.api_id = api_id;
    r.parameter = parameter;
    try {
      pub->publish(r);
    } catch (const std::exception& e) {
      if (dropped++ % 100 == 0) std::cerr << "[go2_twist] publish failed: " << e.what() << std::endl;
    }
  }
};

RosSportLink::RosSportLink(std::chrono::steady_clock::time_point t0) : impl_(new Impl) { impl_->t0 = t0; }

RosSportLink::~RosSportLink() { stop(0.0); }

void RosSportLink::prepareEnvironment(const std::string& cyclonedds_config) {
  ::setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp", 1);
  ::setenv("CYCLONEDDS_URI", ("file://" + cyclonedds_config).c_str(), 1);
  ::unsetenv("ROS_DOMAIN_ID");
  ::unsetenv("ROS_LOCALHOST_ONLY");
}

void RosSportLink::start(int domain_id) {
  if (impl_->th.joinable()) return;
  impl_->th = std::thread([this, domain_id] { impl_->run(domain_id); });
}

void RosSportLink::stop(double linger_s) {
  if (!impl_->th.joinable()) return;
  if (linger_s > 0) std::this_thread::sleep_for(std::chrono::duration<double>(linger_s));
  impl_->stopping = true;
  impl_->th.join();
  impl_->up = false;
  impl_->sub_sport.reset(); impl_->sub_low.reset(); impl_->sub_rc.reset(); impl_->pub.reset(); impl_->node.reset();
  if (impl_->ctx && impl_->ctx->is_valid()) impl_->ctx->shutdown("go2_twist_dora_node stopped");
}

bool RosSportLink::up() const { return impl_->up.load(); }

std::string RosSportLink::error() const {
  std::lock_guard<std::mutex> lk(impl_->mu);
  return impl_->err;
}

unsigned long RosSportLink::dropped() const { return impl_->dropped.load(); }

void RosSportLink::sendMove(double vx, double vy, double wz) {
  impl_->publish(kApiMove, nlohmann::json{{"x", vx}, {"y", vy}, {"z", wz}}.dump());
}

void RosSportLink::sendStopMove() { impl_->publish(kApiStopMove, ""); }

Feedback RosSportLink::feedback() {
  std::lock_guard<std::mutex> lk(impl_->mu);
  return impl_->fb;
}

}  // namespace go2_twist
