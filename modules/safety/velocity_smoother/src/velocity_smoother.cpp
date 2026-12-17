#include "velocity_smoother.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace velocity_smoother {

namespace {

bool isFiniteTwist(const Twist2D& v) {
  return std::isfinite(v.vx) && std::isfinite(v.vy) && std::isfinite(v.wz);
}

std::array<double, 3> toArray(const Twist2D& v) { return {v.vx, v.vy, v.wz}; }

Twist2D fromArray(const std::array<double, 3>& a) { return {a[0], a[1], a[2]}; }

double rampAxis(double curr, double target, double max_accel, double max_decel,
                double dt) {
  if (max_accel == 0.0 && max_decel == 0.0) {
    return target;
  }
  if (dt <= 0.0 || target == curr) {
    return curr;
  }

  const double a = max_accel;   // >= 0
  const double d = -max_decel;  // >= 0

  if (curr >= 0.0) {
    if (target > curr) {
      return std::min(target, curr + a * dt);
    }
    // target < curr
    if (target >= 0.0) {
      return std::max(target, curr - d * dt);
    }
    // Zero crossing: curr >= 0 -> target < 0
    if (curr == 0.0) {
      return std::max(target, -a * dt);
    }
    if (d <= 0.0) {
      return curr;
    }
    const double t_zero = curr / d;
    if (t_zero >= dt) {
      return curr - d * dt;
    }
    const double t_rem = dt - t_zero;
    return std::max(target, -a * t_rem);
  } else {
    if (target < curr) {
      return std::max(target, curr - a * dt);
    }
    // target > curr
    if (target <= 0.0) {
      return std::min(target, curr + d * dt);
    }
    // Zero crossing: curr < 0 -> target > 0
    if (d <= 0.0) {
      return curr;
    }
    const double t_zero = (-curr) / d;
    if (t_zero >= dt) {
      return curr + d * dt;
    }
    const double t_rem = dt - t_zero;
    return std::min(target, a * t_rem);
  }
}

}  // namespace

bool validateParams(const SmootherParams& p, std::string& err) {
  if (!std::isfinite(p.default_dt_s) || p.default_dt_s <= 0.0) {
    err = "velocity_smoother.default_dt_s must be finite and > 0";
    return false;
  }
  if (!std::isfinite(p.max_dt_s) || p.max_dt_s <= 0.0) {
    err = "velocity_smoother.max_dt_s must be finite and > 0";
    return false;
  }
  if (p.default_dt_s > p.max_dt_s) {
    err = "velocity_smoother.default_dt_s must be <= max_dt_s";
    return false;
  }
  if (!isFiniteTwist(p.max_velocity) || !isFiniteTwist(p.min_velocity) ||
      !isFiniteTwist(p.max_accel) || !isFiniteTwist(p.max_decel) ||
      !isFiniteTwist(p.deadband_velocity)) {
    err = "velocity_smoother numeric parameters must all be finite";
    return false;
  }

  constexpr const char* kAxisNames[3] = {"vx", "vy", "wz"};
  const auto max_v = toArray(p.max_velocity);
  const auto min_v = toArray(p.min_velocity);
  const auto max_a = toArray(p.max_accel);
  const auto max_d = toArray(p.max_decel);
  const auto dead = toArray(p.deadband_velocity);

  for (int i = 0; i < 3; ++i) {
    if (max_a[i] < 0.0) {
      err = std::string("velocity_smoother.max_accel.") + kAxisNames[i] +
            " must be >= 0";
      return false;
    }
    if (max_d[i] > 0.0) {
      err = std::string("velocity_smoother.max_decel.") + kAxisNames[i] +
            " must be <= 0";
      return false;
    }
    if ((max_a[i] == 0.0) != (max_d[i] == 0.0)) {
      err = std::string("velocity_smoother.max_accel.") + kAxisNames[i] +
            " and max_decel." + kAxisNames[i] +
            " must either both be 0 (unconstrained) or both be non-zero";
      return false;
    }
    if (dead[i] < 0.0) {
      err = std::string("velocity_smoother.deadband_velocity.") +
            kAxisNames[i] + " must be >= 0";
      return false;
    }
    if (min_v[i] > max_v[i]) {
      err = std::string("velocity_smoother.min_velocity.") + kAxisNames[i] +
            " must be <= max_velocity." + kAxisNames[i];
      return false;
    }
  }
  return true;
}

VelocitySmoother::VelocitySmoother(SmootherParams p) : p_(p) {}

Twist2D VelocitySmoother::smooth(double t, const Twist2D& target,
                                 std::optional<Twist2D> measured) {
  if (!std::isfinite(t) || !isFiniteTwist(target)) {
    reset();
    return Twist2D{};
  }

  if (!p_.enabled) {
    last_cmd_ = target;
    last_t_ = t;
    return target;
  }

  Twist2D curr_twist = last_cmd_;
  if (p_.feedback == FeedbackMode::ClosedLoop && measured.has_value()) {
    if (!isFiniteTwist(*measured)) {
      reset();
      return Twist2D{};
    }
    curr_twist = *measured;
  }

  double dt = p_.default_dt_s;
  if (last_t_.has_value()) {
    dt = std::clamp(t - *last_t_, 0.0, p_.max_dt_s);
  }

  const auto curr = toArray(curr_twist);
  auto tgt = toArray(target);
  const auto max_v = toArray(p_.max_velocity);
  const auto min_v = toArray(p_.min_velocity);
  const auto max_a = toArray(p_.max_accel);
  const auto max_d = toArray(p_.max_decel);
  const auto dead = toArray(p_.deadband_velocity);

  for (int i = 0; i < 3; ++i) {
    if (std::abs(tgt[i]) < dead[i]) {
      tgt[i] = 0.0;
    }
    tgt[i] = std::clamp(tgt[i], min_v[i], max_v[i]);
  }

  std::array<double, 3> ramped{};
  for (int i = 0; i < 3; ++i) {
    ramped[i] = rampAxis(curr[i], tgt[i], max_a[i], max_d[i], dt);
  }

  std::array<double, 3> out = ramped;
  if (p_.scale_velocities) {
    double eta = 1.0;
    for (int i = 0; i < 3; ++i) {
      const bool constrained = (max_a[i] > 0.0 || max_d[i] < 0.0);
      const double dv = tgt[i] - curr[i];
      if (constrained && std::abs(dv) > 1e-9) {
        const double dv_allow = ramped[i] - curr[i];
        const double ratio =
            std::clamp(std::abs(dv_allow) / std::abs(dv), 0.0, 1.0);
        eta = std::min(eta, ratio);
      }
    }
    for (int i = 0; i < 3; ++i) {
      out[i] = curr[i] + eta * (tgt[i] - curr[i]);
    }
  }

  for (int i = 0; i < 3; ++i) {
    if (tgt[i] == 0.0 && std::abs(out[i]) < dead[i]) {
      out[i] = 0.0;
    }
    out[i] = std::clamp(out[i], min_v[i], max_v[i]);
  }

  last_cmd_ = fromArray(out);
  last_t_ = t;
  return last_cmd_;
}

void VelocitySmoother::reset() {
  last_cmd_ = Twist2D{};
  last_t_.reset();
}

}  // namespace velocity_smoother
