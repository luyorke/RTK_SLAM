#include <gtest/gtest.h>

#include <cmath>

#include "rtk_slam_backend/global_initializer.hpp"
#include "rtk_slam_backend/recapture_manager.hpp"

using namespace rtk_slam;

TEST(InitAndRecaptureTest, FourDofInitPreservesGravity) {
  InitConfig cfg;
  cfg.min_travel_m = 3.0;
  cfg.min_samples = 10;
  cfg.max_rmse_xy = 0.15;
  cfg.lever_arm_imu = Eigen::Vector3d(0.15, 0.0, 0.35);

  GlobalInitializer init(cfg);

  // True 4-DoF T_map_odom: yaw = 137 deg, translation = (10.5, -22.3, 4.2), roll = pitch = 0
  const double true_yaw = 137.0 * M_PI / 180.0;
  const gtsam::Pose3 T_map_odom_gt(
      gtsam::Rot3::Rz(true_yaw), gtsam::Point3(10.5, -22.3, 4.2));

  // Generate 16 samples along a 4.5 m curved quadruped path with body pitch/roll oscillations
  // and +/- 0.05 m vertical RTK noise
  for (int i = 0; i < 16; ++i) {
    const double s = static_cast<double>(i) * 0.3;
    const double x = s;
    const double y = 0.4 * std::sin(0.6 * s);
    const double z = 0.45;
    const double yaw = 0.25 * std::cos(0.6 * s);
    const double pitch = 0.12 * std::sin(1.5 * s);
    const double roll = 0.08 * std::cos(1.5 * s);
    const gtsam::Pose3 T_odom_imu(gtsam::Rot3::Ypr(yaw, pitch, roll), gtsam::Point3(x, y, z));

    const gtsam::Pose3 T_map_imu = T_map_odom_gt.compose(T_odom_imu);
    const double z_noise = (i % 2 == 0) ? 0.05 : -0.05;
    const Eigen::Vector3d rtk_enu =
        T_map_imu.translation() + T_map_imu.rotation().matrix() * cfg.lever_arm_imu +
        Eigen::Vector3d(0.0, 0.0, z_noise);

    init.addSample(T_odom_imu, rtk_enu);
  }

  auto result = init.tryInitialize();
  ASSERT_TRUE(result.has_value());

  // Gravity alignment MUST be strictly preserved (roll == 0, pitch == 0)
  const gtsam::Vector3 ypr = result->rotation().ypr();
  EXPECT_NEAR(ypr(2), 0.0, 1e-9);  // roll
  EXPECT_NEAR(ypr(1), 0.0, 1e-9);  // pitch

  double yaw_err = std::atan2(std::sin(ypr(0) - true_yaw), std::cos(ypr(0) - true_yaw));
  EXPECT_LT(std::fabs(yaw_err), 0.5 * M_PI / 180.0);
  EXPECT_LT((result->translation().head<2>() - T_map_odom_gt.translation().head<2>()).norm(), 0.03);
  EXPECT_LT(std::fabs(result->translation().z() - T_map_odom_gt.translation().z()), 0.06);

  // The first Fix and three other samples are outliers. The good cohort spans the route.
  GlobalInitializer robust_init(cfg);
  for (int i = 0; i < 16; ++i) {
    const double s = static_cast<double>(i) * 0.3;
    const gtsam::Pose3 T_odom_imu(gtsam::Rot3::Identity(), gtsam::Point3(s, 0.0, 0.45));
    const gtsam::Pose3 T_map_imu = T_map_odom_gt.compose(T_odom_imu);
    Eigen::Vector3d rtk_enu =
        T_map_imu.translation() + T_map_imu.rotation().matrix() * cfg.lever_arm_imu;
    if (i == 0 || i == 5 || i == 8 || i == 9) {
      rtk_enu.x() += 1.5;
    }
    robust_init.addSample(T_odom_imu, rtk_enu);
  }
  std::vector<size_t> inliers;
  const auto robust = robust_init.tryInitialize(&inliers);
  ASSERT_TRUE(robust.has_value());
  EXPECT_TRUE(robust->equals(T_map_odom_gt, 1e-8));
  EXPECT_EQ(inliers, (std::vector<size_t>{1, 2, 3, 4, 6, 7, 10, 11, 12, 13, 14, 15}));
}

TEST(InitAndRecaptureTest, SlowWalkTenHzNoLivelock) {
  // Quadruped walking slowly (0.10 m/s) with 10 Hz RTK -> 0.01 m between fixes.
  // A naive 80-sample FIFO spans only 0.80 m and livelocks forever; spatial decimation
  // must allow 4-DoF initialization once cumulative displacement reaches min_travel_m.
  InitConfig cfg;
  cfg.min_travel_m = 3.0;
  cfg.min_samples = 10;
  cfg.max_window_samples = 80;
  cfg.max_rmse_xy = 0.15;
  cfg.lever_arm_imu = Eigen::Vector3d(0.10, 0.0, 0.30);

  GlobalInitializer init(cfg);
  const double true_yaw = -0.65;
  const gtsam::Pose3 T_map_odom_gt(gtsam::Rot3::Rz(true_yaw), gtsam::Point3(-4.0, 7.5, 1.2));

  std::optional<gtsam::Pose3> result;
  for (int i = 0; i < 400; ++i) {
    const double s = 0.01 * static_cast<double>(i);  // 0.00 m .. 3.99 m
    const gtsam::Pose3 T_odom_imu(gtsam::Rot3::Identity(), gtsam::Point3(s, 0.05 * std::sin(s), 0.35));
    const gtsam::Pose3 T_map_imu = T_map_odom_gt.compose(T_odom_imu);
    const Eigen::Vector3d rtk_enu =
        T_map_imu.translation() + T_map_imu.rotation().matrix() * cfg.lever_arm_imu;
    init.addSample(T_odom_imu, rtk_enu);
    result = init.tryInitialize();
    if (result.has_value()) {
      break;
    }
  }
  ASSERT_TRUE(result.has_value());
  const gtsam::Vector3 ypr = result->rotation().ypr();
  const double yaw_err = std::atan2(std::sin(ypr(0) - true_yaw), std::cos(ypr(0) - true_yaw));
  EXPECT_LT(std::fabs(yaw_err), 0.5 * M_PI / 180.0);
  EXPECT_LT((result->translation().head<2>() - T_map_odom_gt.translation().head<2>()).norm(), 0.03);
}

TEST(InitAndRecaptureTest, Layer2BlocksSingleMultipathJump) {
  RecaptureConfig cfg;
  cfg.lever_arm_imu = Eigen::Vector3d(0.15, 0.0, 0.35);
  RecaptureManager mgr(cfg);

  const gtsam::Pose3 T_map_odom(gtsam::Rot3::Rz(0.7), gtsam::Point3(5.0, -3.0, 1.0));
  const Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * 1e-4;

  auto makeMeas = [&](double t, const gtsam::Pose3& T_odom_imu, const Eigen::Vector3d& bias) {
    const gtsam::Pose3 T_map_imu = T_map_odom.compose(T_odom_imu);
    RtkMeasurement m;
    m.stamp = t;
    m.tier = RtkTier::kFix;
    m.sigma = Eigen::Vector3d(0.02, 0.02, 0.04);
    m.enu = T_map_imu.translation() + T_map_imu.rotation().matrix() * cfg.lever_arm_imu + bias;
    return m;
  };

  const gtsam::Pose3 p0(gtsam::Rot3::Identity(), gtsam::Point3(0.0, 0.0, 0.45));
  mgr.seedAccepted(makeMeas(0.0, p0, Eigen::Vector3d::Zero()), p0, 0.0);

  // Normal step at t = 1.0 s
  const gtsam::Pose3 p1(gtsam::Rot3::Identity(), gtsam::Point3(1.0, 0.0, 0.45));
  auto res1 = mgr.evaluate(
      makeMeas(1.0, p1, Eigen::Vector3d::Zero()),
      T_map_odom, p1, T_map_odom.compose(p1), cov, 1.0);
  EXPECT_EQ(res1.decision, GateDecision::kAcceptNormal);

  // Multipath jump of 3.0 m at t = 2.0 s -> must reject
  const gtsam::Pose3 p2(gtsam::Rot3::Identity(), gtsam::Point3(2.0, 0.0, 0.45));
  auto res2 = mgr.evaluate(
      makeMeas(2.0, p2, Eigen::Vector3d(3.0, 0.0, 0.0)),
      T_map_odom, p2, T_map_odom.compose(p2), cov, 2.0);
  EXPECT_EQ(res2.decision, GateDecision::kReject);
}

TEST(InitAndRecaptureTest, SustainedNlosBlocked) {
  // Review Focus #3A: Zone B urban canyon with 4.0 m spoofed low-covariance NLOS persisting
  // for 7 s (> outage_timeout_s = 5.0 s) while robot walks only 5.0 m -> allowed drift is
  // 0.05 * 5.0 + 0.50 = 0.75 m << 4.0 m -> EVERY frame MUST be blocked.
  RecaptureConfig cfg;
  cfg.outage_timeout_s = 5.0;
  cfg.confirm_count = 5;
  cfg.drift_ratio = 0.05;
  cfg.drift_margin_m = 0.50;
  cfg.lever_arm_imu = Eigen::Vector3d(0.15, 0.0, 0.35);
  RecaptureManager mgr(cfg);

  const gtsam::Pose3 T_map_odom = gtsam::Pose3::Identity();
  const Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * 1e-4;

  const gtsam::Pose3 p0(gtsam::Rot3::Identity(), gtsam::Point3(0.0, 0.0, 0.45));
  RtkMeasurement m0;
  m0.stamp = 0.0;
  m0.tier = RtkTier::kFix;
  m0.sigma = Eigen::Vector3d(0.02, 0.02, 0.04);
  m0.enu = p0.translation() + cfg.lever_arm_imu;
  mgr.seedAccepted(m0, p0, 0.0);

  // Walk 5 m over 10 s (0.5 m/s) while receiving persistent 4.0 m spoofed Fix at 1 Hz
  for (int sec = 1; sec <= 10; ++sec) {
    const double dist = 0.5 * sec;  // at sec=10, dist=5.0 m -> e_max=0.75 m
    const gtsam::Pose3 p(gtsam::Rot3::Identity(), gtsam::Point3(dist, 0.0, 0.45));
    RtkMeasurement spoof;
    spoof.stamp = static_cast<double>(sec);
    spoof.tier = RtkTier::kFix;
    spoof.sigma = Eigen::Vector3d(0.02, 0.02, 0.04);  // deceptive tiny covariance
    spoof.enu = p.translation() + cfg.lever_arm_imu + Eigen::Vector3d(4.0, 0.0, 0.0);

    auto out = mgr.evaluate(spoof, T_map_odom, p, p, cov, dist);
    EXPECT_EQ(out.decision, GateDecision::kReject) << "Spoofed NLOS bypassed gate at t=" << sec;
  }

  // Sanity check: once clean RTK returns on true trajectory, 5 consistent fixes succeed recapture
  for (int i = 0; i < 5; ++i) {
    const double t = 11.0 + i;
    const double dist = 5.5 + 0.5 * i;
    const gtsam::Pose3 p(gtsam::Rot3::Identity(), gtsam::Point3(dist, 0.0, 0.45));
    RtkMeasurement clean;
    clean.stamp = t;
    clean.tier = RtkTier::kFix;
    clean.sigma = Eigen::Vector3d(0.02, 0.02, 0.04);
    clean.enu = p.translation() + cfg.lever_arm_imu;
    auto out = mgr.evaluate(clean, T_map_odom, p, p, cov, dist);
    if (i == 4) {
      EXPECT_EQ(out.decision, GateDecision::kAcceptRecapture);
    }
  }
}

TEST(InitAndRecaptureTest, PostTunnelRecaptureConvergesGate) {
  // Review Focus #3B: Zone C 50 m tunnel outage over 40 s where LIO drifts by 1.5 m;
  // exiting tunnel gives 5 consistent real Fix frames. Allowed drift = 0.05*50 + 0.5 = 3.0 m >= 1.5 m.
  // Frames 1..4 buffer (kReject), frame 5 triggers kAcceptRecapture with confirmed_batch.size() == 5.
  RecaptureConfig cfg;
  cfg.outage_timeout_s = 5.0;
  cfg.confirm_count = 5;
  cfg.drift_ratio = 0.05;
  cfg.drift_margin_m = 0.50;
  cfg.lever_arm_imu = Eigen::Vector3d(0.15, 0.0, 0.35);
  RecaptureManager mgr(cfg);

  const gtsam::Pose3 T_map_odom = gtsam::Pose3::Identity();
  const Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * 1e-4;

  const gtsam::Pose3 p0(gtsam::Rot3::Identity(), gtsam::Point3(0.0, 0.0, 0.45));
  RtkMeasurement m0;
  m0.stamp = 0.0;
  m0.tier = RtkTier::kFix;
  m0.sigma = Eigen::Vector3d(0.02, 0.02, 0.04);
  m0.enu = p0.translation() + cfg.lever_arm_imu;
  mgr.seedAccepted(m0, p0, 0.0);

  // Robot exits 50 m tunnel at t = 40 s; LIO estimate drifted by (+1.5, 0, 0) wrt truth
  const Eigen::Vector3d lio_drift(1.5, 0.0, 0.0);
  for (int i = 0; i < 5; ++i) {
    const double t = 40.0 + i * 1.0;
    const double true_x = 50.0 + i * 1.0;
    const gtsam::Pose3 gt_pose(gtsam::Rot3::Identity(), gtsam::Point3(true_x, 0.0, 0.45));
    const gtsam::Pose3 lio_pose(
        gtsam::Rot3::Identity(), gtsam::Point3(true_x + lio_drift.x(), 0.0, 0.45));

    RtkMeasurement true_fix;
    true_fix.stamp = t;
    true_fix.tier = RtkTier::kFix;
    true_fix.sigma = Eigen::Vector3d(0.02, 0.02, 0.04);
    true_fix.enu = gt_pose.translation() + cfg.lever_arm_imu;

    auto out = mgr.evaluate(true_fix, T_map_odom, lio_pose, lio_pose, cov, true_x);
    if (i < 4) {
      EXPECT_EQ(out.decision, GateDecision::kReject) << "Should still buffer at i=" << i;
    } else {
      EXPECT_EQ(out.decision, GateDecision::kAcceptRecapture);
      EXPECT_EQ(out.confirmed_batch.size(), 5u);
    }
  }
}
