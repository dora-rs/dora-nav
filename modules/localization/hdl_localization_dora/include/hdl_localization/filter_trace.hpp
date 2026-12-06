#pragma once
// UKF covariance diagnostics for the env-gated test trace only (P4B shakedown 5 cusp: one correction published a yaw
// std of 11.29 deg between 5.0 and 5.3 while the robot stopped; user decision 2026-12-05: instrument before deciding).
// PoseEstimator fills these only when its diagnostics are enabled; they never change the filter.
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include "../../src/json_serialization.h"

namespace hdl_localization {

struct FilterSnapshot {
  double yaw_std_deg = 0;  // as published: JsonSerializer::yawStdFromQuatCov on the normalized mean quaternion
  double asymmetry = 0;    // max |P - P^T|
  double min_eig = 0;      // smallest eigenvalue of (P + P^T) / 2
  double qnorm = 0;        // norm of the mean quaternion (state 6-9)
};

// One correction cycle: the IMU predictions since the previous correction, the no-control predict to the scan stamp,
// and the covariance before the update, after it and after the Vz soft update (the stages that ran).
struct CorrectionDiagnostics {
  int imu_predicts = 0;
  double dt_min = 0, dt_max = 0, dt_sum = 0;
  double scan_dt = -1;  // -1: the scan-time predict did not run
  bool prior_set = false, corrected = false, vz = false;
  FilterSnapshot prior, after_correct, after_vz;
  void add_predict(double dt) {
    dt_min = imu_predicts ? std::min(dt_min, dt) : dt;
    dt_max = imu_predicts ? std::max(dt_max, dt) : dt;
    dt_sum += dt;
    ++imu_predicts;
  }
};

inline FilterSnapshot filter_snapshot(const Eigen::VectorXf& mean, const Eigen::MatrixXf& P) {
  FilterSnapshot s;
  const Eigen::Vector4f q = mean.segment<4>(6);
  s.qnorm = q.norm();
  const Eigen::Vector4f n = q.normalized();
  s.yaw_std_deg = JsonSerializer::yawStdFromQuatCov(n(0), n(3), P(6, 6), P(9, 9), P(6, 9)) * 180.0 / M_PI;
  const Eigen::MatrixXd d = P.cast<double>();
  s.asymmetry = (d - d.transpose()).cwiseAbs().maxCoeff();
  s.min_eig = Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(0.5 * (d + d.transpose()), Eigen::EigenvaluesOnly).eigenvalues().minCoeff();
  return s;
}

inline nlohmann::json to_json(const FilterSnapshot& s) {
  return {{"yaw_std_deg", s.yaw_std_deg}, {"asymmetry", s.asymmetry}, {"min_eig", s.min_eig}, {"qnorm", s.qnorm}};
}

inline nlohmann::json to_json(const CorrectionDiagnostics& d) {
  nlohmann::json j = {{"imu_predicts", d.imu_predicts}, {"dt_min", d.dt_min}, {"dt_max", d.dt_max}, {"dt_sum", d.dt_sum}, {"scan_dt", d.scan_dt}};
  if (d.prior_set) j["prior"] = to_json(d.prior);
  if (d.corrected) j["after_correct"] = to_json(d.after_correct);
  if (d.vz) j["after_vz"] = to_json(d.after_vz);
  return j;
}

}  // namespace hdl_localization
