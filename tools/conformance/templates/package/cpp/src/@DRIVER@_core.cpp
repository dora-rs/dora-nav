// @DRIVER@_core: see @DRIVER@_core.h.
#include "@DRIVER@_core.h"

#include <cmath>
#include <stdexcept>

namespace @NS@ {

namespace {
constexpr double kEps = 1e-9;

double number(const nlohmann::json& j, const char* key, double dflt, bool required) {
  const auto it = j.find(key);
  if (it == j.end() || it->is_null()) {
    if (required) throw std::runtime_error(std::string(key) + ": missing");
    return dflt;
  }
  if (!it->is_number() || !std::isfinite(it->get<double>()))
    throw std::runtime_error(std::string(key) + ": not a finite number");
  return it->get<double>();
}
}  // namespace

Params paramsFromJson(const nlohmann::json& j) {
  if (!j.is_object()) throw std::runtime_error("the config is not a JSON object");
  Params p;
  const auto port = j.find("port");
  if (port == j.end() || !port->is_string() || port->get<std::string>().empty())
    throw std::runtime_error("port: missing (chassis.params.port of the robot profile)");
  p.port = port->get<std::string>();
  p.cmd_timeout_s = number(j, "cmd_timeout_s", p.cmd_timeout_s, false);
  p.stop_hold_s = number(j, "stop_hold_s", p.stop_hold_s, false);
  p.base_silent_s = number(j, "base_silent_s", p.base_silent_s, false);
  p.link_fresh_s = number(j, "link_fresh_s", p.link_fresh_s, false);
  p.min_battery_v = number(j, "min_battery_v", p.min_battery_v, false);
  p.max_v = number(j, "max_v", 0.0, true);
  if (kAckermann) {
    p.max_reverse = number(j, "max_reverse", 0.0, true);
    p.wheelbase = number(j, "wheelbase", 0.0, true);
    p.max_steering_angle = number(j, "max_steering_angle", 0.0, true);
    if (p.wheelbase <= 0.0 || p.max_steering_angle <= 0.0 || p.max_steering_angle >= M_PI / 2)
      throw std::runtime_error("want wheelbase > 0 and 0 < max_steering_angle < pi/2");
  } else {
    p.max_reverse = number(j, "max_reverse", 0.0, false);
    p.max_w = number(j, "max_w", 0.0, true);
  }
  if (p.max_v < 0.0 || p.max_reverse < 0.0 || p.max_w < 0.0) throw std::runtime_error("negative speed cap");
  if (p.cmd_timeout_s <= 0.0 || p.cmd_timeout_s > dora_nav::chassis::kMaxCmdTimeoutS)
    throw std::runtime_error("cmd_timeout_s: want 0 < cmd_timeout_s <= 0.5 (contract rule 2)");
  if (p.base_silent_s <= 0.0 || p.base_silent_s > dora_nav::chassis::kBaseEventS)
    throw std::runtime_error("base_silent_s: want 0 < base_silent_s <= 1.0 (contract rule 3)");
  return p;
}

Out Core::convert(double v, double w) const {
  if (kAckermann) {
    const auto c = dora_nav::chassis::ackermannCommand(v, w, p_.wheelbase, p_.max_steering_angle, p_.max_v,
                                                       p_.max_reverse);
    return Out::motion(c.v, c.steer, true);
  }
  const auto c = dora_nav::chassis::differentialCommand(v, w, p_.max_v, p_.max_w, p_.max_reverse);
  return Out::motion(c.v, c.w, true);
}

std::vector<Out> Core::onArm(double t, bool arm) {
  if (!arm) {
    beginStop(t, "disarm");
    return {};
  }
  if (mode_ == "armed") return {};   // never a second command-mode request
  if (mode_ == "stopping") return refuse("stopping");
  if (estop_) return refuse("estop");
  if (!base_.heard_t || t - *base_.heard_t > p_.base_silent_s) return refuse("no_base_state");
  if (base_.rc.value_or(false)) return refuse("rc_mode");
  if (base_.fault != 0) return refuse("base_fault");
  if (p_.min_battery_v > 0.0 && base_.battery_v && *base_.battery_v < p_.min_battery_v) return refuse("low_battery");
  mode_ = "armed";
  reason_ = "armed";
  armed_since_ = t;
  standby_pending_ = false;
  return {Out::mode(true)};
}

void Core::onEstop(double t, bool on) {
  estop_ = on;
  if (on) beginStop(t, "estop");
}

void Core::onCmdVel(double t, double v, double w) {
  cmd_t_ = t;
  cmd_v_ = v;
  cmd_w_ = w;
}

bool Core::onStop(double t) {
  beginStop(t, "shutdown");
  return mode_ == "stopping";
}

void Core::beginStop(double t, const std::string& why) {
  if (mode_ != "armed") return;
  mode_ = "stopping";
  reason_ = why;
  stop_since_ = t;
}

std::vector<Out> Core::tick(double t, std::optional<nlohmann::json>* state) {
  std::vector<Out> out;
  const bool live = base_.heard_t && t - *base_.heard_t <= p_.link_fresh_s + kEps;
  if (mode_ == "armed") {
    const double heard = base_.heard_t ? *base_.heard_t : armed_since_;
    if (t - heard > p_.base_silent_s) {
      beginStop(t, "base_silent");
      standby_pending_ = true;
    } else if (base_.rc.value_or(false)) {
      beginStop(t, "rc_override");
    } else if (base_.fault != 0) {
      beginStop(t, "base_fault");
    }
  }
  if (mode_ == "armed") {
    const bool fresh = live && cmd_t_ && t - *cmd_t_ <= p_.cmd_timeout_s + kEps;
    out.push_back(fresh ? convert(cmd_v_, cmd_w_) : Out::motion(0.0, 0.0, true));
  } else if (mode_ == "stopping") {
    if (t - stop_since_ < p_.stop_hold_s - kEps) {
      out.push_back(Out::motion(0.0, 0.0, false));
    } else {
      out.push_back(Out::mode(false));
      if (live) standby_pending_ = false;
      mode_ = "disarmed";
    }
  } else if (standby_pending_ && live) {   // disarmed after base_silent and the base is back
    standby_pending_ = false;
    if (base_.command_mode) out.push_back(Out::mode(false));
  }
  if (state != nullptr) {
    const std::string key = mode_ + "|" + reason_ + "|" + std::to_string(base_.control_mode) + "|" +
                            std::to_string(base_.fault) + (estop_ ? "|e" : "") +
                            (base_.rc ? (*base_.rc ? "|rc" : "|-") : "");
    if (throttle_.due(key, t)) *state = stateJson();
  }
  return out;
}

std::vector<Out> Core::finalOuts(double t) {
  if (mode_ == "disarmed") return {};
  mode_ = "disarmed";
  reason_ = "shutdown";
  stop_since_ = t;
  const Out zero = Out::motion(0.0, 0.0, false);
  return {zero, zero, zero, Out::mode(false)};
}

nlohmann::json Core::stateJson() const {
  nlohmann::json j = dora_nav::chassis::stateMessage(mode_ == "armed", reason_, 0.0, base_.rc);
  j.erase("timestamp");   // the node stamps it with the wall clock when it sends
  j["mode"] = mode_;
  j["estop"] = estop_;
  j["control_mode"] = base_.control_mode;
  j["error_code"] = base_.fault;
  if (base_.battery_v) j["battery_v"] = *base_.battery_v;
  return j;
}

}  // namespace @NS@
