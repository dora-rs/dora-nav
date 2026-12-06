// UKF covariance diagnostics for the env-gated test trace (P4B shakedown 5 cusp: one correction published yaw std
// 11.29 deg between 5.0 and 5.3 while the robot stopped; user decision 2026-12-05: instrument before deciding).
#include <gtest/gtest.h>
#include <cmath>
#include <hdl_localization/filter_trace.hpp>
#include "../src/json_serialization.h"
using namespace hdl_localization;

static Eigen::VectorXf meanAtYaw(float yaw){
  Eigen::VectorXf m=Eigen::VectorXf::Zero(16);m(6)=std::cos(yaw/2)*1.02f;m(9)=std::sin(yaw/2)*1.02f;return m;   // unnormalized, as the UKF mean can be
}

TEST(FilterTrace,YawStdIsThePublishedFormulaOnTheNormalizedQuaternion){
  auto m=meanAtYaw(1.6214f);Eigen::MatrixXf P=Eigen::MatrixXf::Identity(16,16)*0.002f;P(6,9)=P(9,6)=-0.0005f;
  const auto s=filter_snapshot(m,P);
  const Eigen::Vector4f q=m.segment<4>(6).normalized();
  EXPECT_NEAR(s.yaw_std_deg,JsonSerializer::yawStdFromQuatCov(q(0),q(3),P(6,6),P(9,9),P(6,9))*180/M_PI,1e-6);
  EXPECT_NEAR(s.qnorm,1.02,1e-5);EXPECT_EQ(s.asymmetry,0.);EXPECT_NEAR(s.min_eig,.0015,1e-6);   // eigenvalues .002 +- .0005 and .002
}

TEST(FilterTrace,ReportsAsymmetryAndAnIndefiniteCovariance){
  Eigen::MatrixXf P=Eigen::MatrixXf::Identity(16,16)*0.01f;P(0,1)=.05f;P(1,0)=.03f;P(12,12)=-.2f;
  const auto s=filter_snapshot(meanAtYaw(0),P);
  EXPECT_NEAR(s.asymmetry,.02,1e-7);EXPECT_NEAR(s.min_eig,-.2,1e-6);   // eigenvalues of the symmetric part
}

TEST(FilterTrace,CountsImuPredictionsBetweenCorrections){
  CorrectionDiagnostics d;d.add_predict(.010);d.add_predict(.0555);d.add_predict(.020);
  EXPECT_EQ(d.imu_predicts,3);EXPECT_DOUBLE_EQ(d.dt_min,.010);EXPECT_DOUBLE_EQ(d.dt_max,.0555);EXPECT_NEAR(d.dt_sum,.0855,1e-12);
}

TEST(FilterTrace,JsonCarriesEveryStageRecorded){
  CorrectionDiagnostics d;d.add_predict(.01);d.scan_dt=.000083;
  d.prior=filter_snapshot(meanAtYaw(0),Eigen::MatrixXf::Identity(16,16)*.01f);d.prior_set=true;
  d.after_correct=filter_snapshot(meanAtYaw(0),Eigen::MatrixXf::Identity(16,16)*.001f);d.corrected=true;
  const auto j=to_json(d);
  EXPECT_EQ(j.at("imu_predicts"),1);EXPECT_DOUBLE_EQ(j.at("scan_dt").get<double>(),.000083);
  EXPECT_TRUE(j.contains("prior"));EXPECT_TRUE(j.contains("after_correct"));EXPECT_FALSE(j.contains("after_vz"));   // the Vz step did not run
  for(auto k:{"yaw_std_deg","asymmetry","min_eig","qnorm"})EXPECT_TRUE(j.at("prior").contains(k))<<k;
}
