// dora_nav/chassis_contract.hpp -- helpers for a C++ chassis adapter that keeps Dora Nav's chassis contract
// (docs/CHASSIS_CONTRACT.md; interface chassis_contract, contracts/versions.yaml). Header-only: C++17 + nlohmann-json,
// no dora, no Dora Nav internals. Robot packages get a copy (tools/conformance/new_kit.py --package --lang cpp writes
// it to third_party/dora_nav/) or use this one (-DDORA_NAV_ROOT=<a Dora Nav checkout>). It only helps: what a package
// needs from the contract is declared in its manifest (requires.chassis_contract) and checked by the conformance kit.
//
//   parseCmdVel   cmd_vel {"linear":{"x"},"angular":{"z"}}: missing fields 0; not an object or a value that is not a
//                 finite number -> nullopt (the message is ignored)
//   parseArm      {"arm": bool} -> that bool; anything else -> nullopt (ignored)
//   parseEstop    {"estop": bool} -> that bool; ANYTHING else (empty, not JSON, no key, not a bool) -> true: a broken
//                 e-stop message must stop the robot, never be dropped
//   ackermannCommand / differentialCommand   the contract's conversion and caps of cmd_vel (sections "输入", "阿克曼")
//   StateThrottle  state on every change and at least every kStatePeriodS
//   stateMessage   the required state fields {"armed","reason"} (+ "timestamp", and "rc" only when known)
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

// The chassis_contract version this header is current with (contracts/versions.yaml; checked by
// tools/conformance/tests/test_new_kit_package.py). Its helpers cover 1.1 (cmd_vel, arm, estop, state with the optional
// rc); 1.2 and 1.3 only added optional items it has no helpers for (measured feedback, source time, local readiness;
// the execution /2 ports). A driver declares the major (chassis_contract_version: 1).
#define DORA_NAV_CHASSIS_CONTRACT_MAJOR 1
#define DORA_NAV_CHASSIS_CONTRACT_MINOR 3

namespace dora_nav {
namespace chassis {

constexpr int kContractMajor = DORA_NAV_CHASSIS_CONTRACT_MAJOR;
constexpr int kContractMinor = DORA_NAV_CHASSIS_CONTRACT_MINOR;
constexpr double kStatePeriodS = 0.2;    // state at least this often (rule 7)
constexpr double kMaxCmdTimeoutS = 0.5;  // cmd_timeout_s must not exceed it (rule 2: cmd_gate's stale_cmd)
constexpr double kBaseEventS = 1.0;      // base-side events (rc, fault, silent) and a lost upstream: disarm within this
constexpr double kStandstillV = 1e-6;    // Ackermann: |v| below this is no speed (no turning in place)

struct Twist {
  double v = 0.0;  // linear.x, m/s
  double w = 0.0;  // angular.z, rad/s
};

namespace detail {
inline nlohmann::json parse(const char* data, std::size_t len) {
  if (data == nullptr || len == 0) return nlohmann::json(nlohmann::json::value_t::discarded);
  return nlohmann::json::parse(data, data + len, nullptr, /*allow_exceptions=*/false);
}
inline bool finiteNumber(const nlohmann::json& j) { return j.is_number() && std::isfinite(j.get<double>()); }
}  // namespace detail

// cmd_vel: missing fields are 0; nullopt when it is not an object or linear / angular is not an object or x / z is
// not a finite number.
inline std::optional<Twist> parseCmdVel(const char* data, std::size_t len) {
  const nlohmann::json j = detail::parse(data, len);
  if (j.is_discarded() || !j.is_object()) return std::nullopt;
  Twist t;
  for (const auto& [key, field, out] : {std::make_tuple("linear", "x", &t.v), std::make_tuple("angular", "z", &t.w)}) {
    const auto it = j.find(key);
    if (it == j.end()) continue;
    if (!it->is_object()) return std::nullopt;
    const auto f = it->find(field);
    if (f == it->end()) continue;
    if (!detail::finiteNumber(*f)) return std::nullopt;
    *out = f->get<double>();
  }
  return t;
}

// arm: {"arm": bool}; nullopt for anything else (ignored: only an explicit arm arms).
inline std::optional<bool> parseArm(const char* data, std::size_t len) {
  const nlohmann::json j = detail::parse(data, len);
  if (j.is_discarded() || !j.is_object()) return std::nullopt;
  const auto it = j.find("arm");
  if (it == j.end() || !it->is_boolean()) return std::nullopt;
  return it->get<bool>();
}

// estop: {"estop": bool} -> that bool. Anything else -> true, and *well_formed (if given) false.
inline bool parseEstop(const char* data, std::size_t len, bool* well_formed = nullptr) {
  bool ok = false, on = true;
  const nlohmann::json j = detail::parse(data, len);
  if (!j.is_discarded() && j.is_object()) {
    const auto it = j.find("estop");
    if (it != j.end() && it->is_boolean()) {
      ok = true;
      on = it->get<bool>();
    }
  }
  if (well_formed != nullptr) *well_formed = ok;
  return on;
}

struct SteerCommand {
  double v = 0.0;      // m/s, in [-max_reverse, max_v]
  double steer = 0.0;  // rad, the centre (bicycle) angle, |steer| <= max_steering_angle
};

// Ackermann (contract section "阿克曼"): steer = atan(wheelbase * w / v) capped at max_steering_angle (reversing keeps
// the curvature w / v); v capped to [-max_reverse, max_v]; |v| < kStandstillV -> (0, 0): no turning in place, and
// atan(w / 0) is never evaluated. Convert the centre angle to what the base takes (e.g. the inner wheel's) after this.
inline SteerCommand ackermannCommand(double v, double w, double wheelbase, double max_steering_angle, double max_v,
                                     double max_reverse) {
  if (!std::isfinite(v) || !std::isfinite(w) || std::fabs(v) < kStandstillV) return {};
  double steer = std::atan(wheelbase * w / v);
  steer = std::clamp(steer, -max_steering_angle, max_steering_angle);
  return {std::clamp(v, -max_reverse, max_v), steer};
}

// Differential: v in [-max_reverse, max_v] (max_reverse 0: a backwards command gives v 0, never forwards), |w| <= max_w.
inline Twist differentialCommand(double v, double w, double max_v, double max_w, double max_reverse = 0.0) {
  if (!std::isfinite(v) || !std::isfinite(w)) return {};
  return {std::clamp(v, -max_reverse, max_v), std::clamp(w, -max_w, max_w)};
}

// State cadence: due() is true on every change of the key (whatever identifies the state: mode, reason, ...) and
// otherwise at least every kStatePeriodS.
class StateThrottle {
 public:
  bool due(const std::string& key, double t) {
    if (!sent_ || key != key_ || t - last_t_ >= kStatePeriodS - 1e-9) {
      sent_ = true;
      key_ = key;
      last_t_ = t;
      return true;
    }
    return false;
  }

 private:
  bool sent_ = false;
  std::string key_;
  double last_t_ = 0.0;
};

// The required state fields; add the base's own (mode, estop, control_mode, error_code with 0 = no fault, battery_v)
// to the returned object. rc only when the base tells (nullopt: leave it out, never guess).
inline nlohmann::json stateMessage(bool armed, const std::string& reason, double timestamp,
                                   std::optional<bool> rc = std::nullopt) {
  nlohmann::json j{{"timestamp", timestamp}, {"armed", armed}, {"reason", reason}};
  if (rc.has_value()) j["rc"] = *rc;
  return j;
}

}  // namespace chassis
}  // namespace dora_nav
