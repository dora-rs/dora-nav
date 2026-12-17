#pragma once

#include <optional>
#include <string>

namespace velocity_smoother {

struct Twist2D {
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

enum class FeedbackMode { OpenLoop, ClosedLoop };

struct SmootherParams {
  bool enabled = false;
  FeedbackMode feedback = FeedbackMode::OpenLoop;
  bool scale_velocities = false;
  double default_dt_s = 0.05;
  double max_dt_s = 0.25;
  Twist2D max_velocity{0.5, 0.0, 1.0};
  Twist2D min_velocity{0.0, 0.0, -1.0};
  Twist2D max_accel{1.0, 0.0, 2.0};
  Twist2D max_decel{-1.0, 0.0, -2.0};
  Twist2D deadband_velocity{0.0, 0.0, 0.0};
};

bool validateParams(const SmootherParams& p, std::string& err);

class VelocitySmoother {
 public:
  explicit VelocitySmoother(SmootherParams p = {});

  Twist2D smooth(double t, const Twist2D& target,
                 std::optional<Twist2D> measured = std::nullopt);
  void reset();
  const Twist2D& lastOutput() const { return last_cmd_; }
  const SmootherParams& params() const { return p_; }

 private:
  SmootherParams p_;
  Twist2D last_cmd_{};
  std::optional<double> last_t_;
};

}  // namespace velocity_smoother
