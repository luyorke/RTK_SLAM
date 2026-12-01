#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include "rtk_slam_backend/geo_converter.hpp"
#include "rtk_slam_backend/lio_interpolator.hpp"
#include "rtk_slam_backend/rtk_lever_arm_factor.hpp"
#include "rtk_slam_backend/rtk_quality_gate.hpp"

using namespace rtk_slam;

TEST(CoreMathTest, GeoConverterRoundtrip) {
  GeoConverter geo;
  EXPECT_FALSE(geo.isInitialized());

  const double lat0 = 48.7758;
  const double lon0 = 9.1829;
  const double alt0 = 250.0;
  geo.setOrigin(lat0, lon0, alt0);
  ASSERT_TRUE(geo.isInitialized());

  // Origin maps to (0, 0, 0)
  EXPECT_LT(geo.forward(lat0, lon0, alt0).norm(), 1e-9);

  // Known ENU offset -> reverse -> forward roundtrip accuracy < 1e-6 m
  const Eigen::Vector3d target_enu(123.45, -67.89, 12.34);
  const Eigen::Vector3d lla = geo.reverse(target_enu);
  const Eigen::Vector3d enu_back = geo.forward(lla.x(), lla.y(), lla.z());
  EXPECT_LT((enu_back - target_enu).norm(), 1e-6);
}

TEST(CoreMathTest, LeverArmJacobianMatchesNumerical) {
  const gtsam::Rot3 R = gtsam::Rot3::Ypr(0.85, 15.0 * M_PI / 180.0, -12.0 * M_PI / 180.0);
  const gtsam::Point3 t(12.3, -4.5, 1.8);
  const gtsam::Pose3 pose(R, t);
  const gtsam::Point3 lever_arm(0.15, -0.05, 0.35);
  const gtsam::Point3 measured_enu(12.6, -4.2, 2.3);

  auto noise = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(0.02, 0.02, 0.04));
  RtkLeverArmFactor factor(0, measured_enu, lever_arm, noise);

  gtsam::Matrix H_analytical;
  const gtsam::Vector err = factor.evaluateError(pose, H_analytical);

  const gtsam::Vector3 expected_err = (t + R.matrix() * lever_arm) - measured_enu;
  EXPECT_LT((err - expected_err).norm(), 1e-12);

  const gtsam::Matrix H_numerical = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose3>(
      [&factor](const gtsam::Pose3& p) { return factor.evaluateError(p); }, pose, 1e-6);

  ASSERT_EQ(H_analytical.rows(), 3);
  ASSERT_EQ(H_analytical.cols(), 6);
  EXPECT_LT((H_analytical - H_numerical).cwiseAbs().maxCoeff(), 1e-6);
}

TEST(CoreMathTest, OneHzRtkWithTimeOffsetAndPitch) {
  // Quadruped walking at 1.5 m/s along +X with 15-deg sinusoidal pitch oscillation at 1 Hz,
  // 10 Hz LIO poses, 1 Hz RTK with 100 ms GNSS latency (time_offset_gnss = +0.10 s),
  // and 3D lever arm [0.15, 0.0, 0.35] m.
  const Eigen::Vector3d lever_arm(0.15, 0.0, 0.35);
  const double time_offset_gnss = 0.10;

  auto truePose = [](double t) {
    const double x = 1.5 * t;
    const double y = 0.2 * std::sin(0.5 * t);
    const double z = 0.45 + 0.03 * std::sin(2.0 * M_PI * t);
    const double pitch = (15.0 * M_PI / 180.0) * std::sin(2.0 * M_PI * t);
    const double roll = (5.0 * M_PI / 180.0) * std::cos(2.0 * M_PI * t);
    const double yaw = 0.1 * t;
    return gtsam::Pose3(gtsam::Rot3::Ypr(yaw, pitch, roll), gtsam::Point3(x, y, z));
  };

  LioInterpolator interp(500);
  for (int i = 0; i <= 50; ++i) {
    const double t = i * 0.1;  // 10 Hz LIO
    interp.addPose(t, truePose(t));
  }

  // Keyframe at t_kf = 2.0 s; 1 Hz RTK raw timestamp is 2.13 s -> corrected time is 2.23 s
  const double t_kf = 2.0;
  const double t_rtk_raw = 2.13;
  const double t_rtk_corr = t_rtk_raw + time_offset_gnss;  // 2.23 s (between 2.2 and 2.3 s)

  const gtsam::Pose3 gt_at_rtk = truePose(t_rtk_corr);
  const Eigen::Vector3d z_rtk_enu = gt_at_rtk.translation() + gt_at_rtk.rotation().matrix() * lever_arm;

  auto l_eff = interp.computeEffectiveLeverArm(t_kf, t_rtk_corr, lever_arm);
  ASSERT_TRUE(l_eff.has_value());

  // Optimize keyframe X_k with known orientation (tight roll/pitch/yaw prior) and 1 Hz RTK factor
  const gtsam::Pose3 gt_kf = truePose(t_kf);
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initial;
  auto rtk_noise = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(0.02, 0.02, 0.04));
  auto rot_prior = gtsam::noiseModel::Diagonal::Sigmas(
      (gtsam::Vector(6) << 0.005, 0.005, 0.005, 10.0, 10.0, 10.0).finished());
  graph.add(gtsam::PriorFactor<gtsam::Pose3>(0, gt_kf, rot_prior));
  graph.emplace_shared<RtkLeverArmFactor>(0, z_rtk_enu, *l_eff, rtk_noise);

  // Start from 1.2 m drifted guess
  initial.insert(0, gtsam::Pose3(gt_kf.rotation(), gt_kf.translation() + gtsam::Point3(1.2, -0.8, 0.4)));
  const gtsam::Values result = gtsam::LevenbergMarquardtOptimizer(graph, initial).optimize();
  const gtsam::Pose3 est_kf = result.at<gtsam::Pose3>(0);

  EXPECT_LT((est_kf.translation() - gt_kf.translation()).norm(), 0.02);
}

TEST(CoreMathTest, NanZeroCovAndOutOfOrderRtk) {
  GeoConverter geo;
  geo.setOrigin(48.7758, 9.1829, 250.0);

  RtkGateConfig cfg;
  cfg.fix_status_values = {2};
  cfg.float_status_values = {1};
  cfg.fix_sigma_xy_min = 0.02;
  cfg.fix_sigma_z_min = 0.04;
  RtkQualityGate gate(cfg);

  // 1. NaN latitude rejected
  RawNavSatInput nan_msg;
  nan_msg.stamp = 10.0;
  nan_msg.status = 2;
  nan_msg.latitude = std::numeric_limits<double>::quiet_NaN();
  nan_msg.longitude = 9.1829;
  nan_msg.altitude = 250.0;
  nan_msg.position_covariance = {0.0001, 0, 0, 0, 0.0001, 0, 0, 0, 0.0004};
  EXPECT_FALSE(gate.filter(nan_msg, geo).has_value());

  // 2. Inf altitude rejected
  RawNavSatInput inf_msg = nan_msg;
  inf_msg.stamp = 10.1;
  inf_msg.latitude = 48.7758;
  inf_msg.altitude = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(gate.filter(inf_msg, geo).has_value());

  // 3. Valid Fix with zero covariance [0,0,0] must NOT inject zero variance -> clamped to (0.02, 0.02, 0.04)
  RawNavSatInput zero_cov;
  zero_cov.stamp = 10.2;
  zero_cov.status = 2;
  zero_cov.latitude = 48.7758;
  zero_cov.longitude = 9.1829;
  zero_cov.altitude = 250.0;
  zero_cov.position_covariance = {0.0, 0, 0, 0, 0.0, 0, 0, 0, 0.0};
  EXPECT_FALSE(gate.filter(zero_cov, geo).has_value());
  zero_cov.covariance_type = 2;  // Receiver explicitly reports diagonal covariance.
  auto out = gate.filter(zero_cov, geo);
  ASSERT_TRUE(out.has_value());
  EXPECT_EQ(out->tier, RtkTier::kFix);
  EXPECT_NEAR(out->sigma.x(), 0.02, 1e-9);
  EXPECT_NEAR(out->sigma.y(), 0.02, 1e-9);
  EXPECT_NEAR(out->sigma.z(), 0.04, 1e-9);

  // 4. Negative covariance rejected
  RawNavSatInput neg_cov = zero_cov;
  neg_cov.stamp = 10.3;
  neg_cov.position_covariance = {-0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01};
  EXPECT_FALSE(gate.filter(neg_cov, geo).has_value());

  // 5. Out-of-order / duplicate timestamp rejected
  RawNavSatInput old_msg = zero_cov;
  old_msg.stamp = 10.15;
  EXPECT_FALSE(gate.filter(old_msg, geo).has_value());
  old_msg.stamp = 10.2;
  EXPECT_FALSE(gate.filter(old_msg, geo).has_value());

  // 6. Single/NO_FIX status (-1) rejected
  RawNavSatInput no_fix = zero_cov;
  no_fix.stamp = 10.4;
  no_fix.status = -1;
  EXPECT_FALSE(gate.filter(no_fix, geo).has_value());
}
