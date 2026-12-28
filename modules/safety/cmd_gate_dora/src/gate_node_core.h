// GateNodeCore -- what only the Dora gate node adds around GateLogic (Plan 7 design §4.5): the gate starts disarmed and
// outputs zero until an explicit arm; the e-stop also disarms (after its release the gate stays "disarmed" until armed
// again, and an arm while the e-stop is held is ignored); the goal cancel is a message (no service to wait for). tick()
// runs on the node's timer, so a status that stops arriving still times out (M3 final review I4).
// Plan 7 M5b: every armed -> disarmed transition (disarm, e-stop, or the chassis reporting not armed once
// chassis_arm_grace_s has passed since arming) cancels the goal once on the next tick, with its reason ("disarm",
// "estop", "chassis:<chassis reason>"); a loc_lost cancel in the same tick is merged into it. While still disarmed the
// cancel is repeated once cancel_repeat_s (0.2 s) later: a goal_resume resend already in flight when the first one
// went out would otherwise become ACTIVE behind it and drive on after a re-arm (M5b final review I1).
// Navigation interface v1 (docs/NAV_API.md, 2026-11-29): a user's cancel request while armed cancels the goal once
// (reason "user") through the same cancel output; the gate stays armed. While disarmed there is no goal to cancel.
#pragma once

#include <string>

#include <deque>
#include <memory>
#include "execution_gate.h"
#include "execution_v2.h"

#include "gate_logic.h"
#include "collision_monitor.h"
#include "velocity_smoother.h"
#include "dora_nav/execution_contract.hpp"

namespace cmd_gate_dora {

struct SafetyPipelineConfig {
  collision_monitor::MonitorParams collision;
  velocity_smoother::SmootherParams smoother;
};

class GateNodeCore {
 public:
  explicit GateNodeCore(GateParams p = {}, double chassis_arm_grace_s = 0.5,
                        SafetyPipelineConfig safety = {});
  void on_cmd(double t, double vx, double wz) { on_cmd(t, vx, 0.0, wz); }
  void on_cmd(double t, double vx, double vy, double wz, const nlohmann::json& execution = {});   // vy capped by GateParams::max_vy (default 0: forced to 0)
  void on_status(double t, int code);
  void on_scan(double t, const nav_costmap::LaserScan& scan);
  void on_estop(double t, bool on,uint64_t now_ns=0);
  void on_arm(double t, bool arm,uint64_t now_ns=0);
  void on_chassis(double t, bool armed, const std::string& reason);
  // A user's cancel (navigation interface): goal_id "" = whatever goal is active, else only that goal (or a resend
  // of it): the consumers (controller, planners, goal_resume) check it. One per tick, in order; a disarm / e-stop
  // cancels every goal and drops the queued ones; a loc_lost cancel in the same tick goes first.
  void on_cancel_request(double t, const std::string& goal_id = "", const nlohmann::json& execution = {});
  struct Tick {
    Twist cmd;
    std::string reason, cancel_reason, cancel_goal_id;
    bool armed = false, estop = false, cancel = false;
    nlohmann::json cancel_execution;
    bool safety_active = false;
    std::string collision_reason;
    double speed_scale = 1.0;
    bool smoothed = false;
  };
  Tick tick(double t, uint64_t now_ns = 0);
  void observe_execution_clocks(uint64_t mono_before,uint64_t boottime,uint64_t mono_after);
  void enable_execution(const nlohmann::json& config);
  nlohmann::json on_execution(double t,uint64_t now,const nlohmann::json& request);
  void on_execution_localization(const nlohmann::json& sample,uint64_t now);
  void on_execution_feedback(const nlohmann::json& sample,uint64_t now);
  nlohmann::json execution_state() const;
  void enable_execution_v2(const nlohmann::json&,const std::string& own_instance);
  bool execution_v2_enabled() const { return bool(execution_v2_); }
  GateActions take_execution_actions();
  void on_execution_raw(const std::string& port,const std::string& wire,double t,uint64_t now);
  void stop_execution_v2(const std::string& reason,uint64_t now);


 private:
  void disarm(const std::string& why);
  GateLogic logic_;
  collision_monitor::CollisionMonitor collision_;
  velocity_smoother::VelocitySmoother smoother_;
  std::unique_ptr<ExecutionGate> execution_;
  std::unique_ptr<ExecutionGateV2> execution_v2_;
  GateActions execution_actions_;
  bool clocks_v2_seen_=false;
  int64_t clocks_v2_low_=0,clocks_v2_high_=0;
  nlohmann::json command_execution_;
  uint64_t execution_now_=0;
  double chassis_arm_grace_s_, armed_since_ = 0;
  bool armed_ = false, estop_ = false;
  std::string pending_cancel_;  // reason of a disarm not yet announced; empty: none
  struct UserCancel { std::string goal_id; nlohmann::json execution; };
  std::deque<UserCancel> user_cancels_;  // user cancel requests not yet sent: their goal_id ("" = any)
  static constexpr size_t max_user_cancels = 8;
  std::string repeat_reason_;   // the announced disarm's reason, repeated once at repeat_at_ while still disarmed
  double repeat_at_ = 0;
  static constexpr double cancel_repeat_s = 0.2;
};

// Load cmd_gate JSON configuration including optional collision_monitor and velocity_smoother blocks.
bool loadGateConfig(const std::string& path, GateParams& p, double& chassis_arm_grace_s,
                    SafetyPipelineConfig& safety, nlohmann::json& execution_config, std::string& err);

// The node's start-up line (stdout): the config file and the parameters in force (min_vx only when set).
std::string startupLine(const std::string& cfg, const GateParams& p,
                        const SafetyPipelineConfig& safety = {});

}  // namespace cmd_gate_dora
