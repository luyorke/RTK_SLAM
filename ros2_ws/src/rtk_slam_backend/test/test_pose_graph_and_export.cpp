#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "rtk_slam_backend/pose_graph_manager.hpp"
#include "rtk_slam_backend/trajectory_exporter.hpp"

using namespace rtk_slam;
namespace fs = std::filesystem;

TEST(PoseGraphAndExportTest, LoopRequiresSeparationInPathAndKeyframes) {
  PoseGraphManager pg;
  for (int i = 0; i <= 10; ++i) {
    const auto pose = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(i, 0, 0));
    pg.addPreInitKeyframe(i * 10.0, pose);
  }
  pg.initializeGraph(gtsam::Pose3::Identity());
  for (int i = 9; i >= 0; --i) {
    pg.addKeyframe(200.0 - i * 10.0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(i, 0, 0)));
  }
  EXPECT_FALSE(pg.hasLoopSeparation(9, 20, 30.0, 5, 15.0));
  EXPECT_FALSE(pg.hasLoopSeparation(0, 20, 30.0, 21, 15.0));
  EXPECT_TRUE(pg.hasLoopSeparation(0, 20, 30.0, 5, 15.0));
}

TEST(PoseGraphAndExportTest, OfflineCorrectionInterpolatesBetweenKeyframes) {
  auto pose = [](double x) { return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0, 0)); };
  const std::vector<KeyframeRecord> keyframes{{0, 0.0, pose(0)}, {1, 2.0, pose(2)}};
  const std::vector<DenseOdomEntry> frames{
      {0.0, pose(0), 0}, {1.0, pose(1), 0}, {2.0, pose(2), 1}, {3.0, pose(3), 1}};
  gtsam::Values estimates;
  estimates.insert(gtsam::Symbol('x', 0), pose(0));
  estimates.insert(gtsam::Symbol('x', 1), pose(4));
  const auto dir = fs::temp_directory_path() / "rtk_slam_interpolated_export";
  ASSERT_TRUE(TrajectoryExporter::writeOfflineTrajectory(
      dir.string(), frames, estimates, keyframes, gtsam::Pose3::Identity()));
  std::ifstream output(dir / "traj_offline.txt");
  for (const double expected_x : {0., 2., 4., 5.}) {
    std::string line;
    ASSERT_TRUE(static_cast<bool>(std::getline(output, line)));
    std::istringstream fields(line);
    double stamp, x;
    ASSERT_TRUE(static_cast<bool>(fields >> stamp >> x));
    EXPECT_NEAR(x, expected_x, 1e-8);
  }
  fs::remove(dir / "traj_offline.txt");
  fs::remove(dir);
}

TEST(PoseGraphAndExportTest, RepeatedStationaryFixesKeepYawAnchor) {
  PoseGraphManager pg;
  pg.addPreInitKeyframe(0.0, gtsam::Pose3::Identity());
  pg.initializeGraph(gtsam::Pose3::Identity());
  RtkFactorRequest fix{0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                      Eigen::Vector3d(0.02, 0.02, 0.04)};
  for (int i = 0; i < 5; ++i) {
    pg.addRtkFactor(fix);
  }
  EXPECT_FALSE(pg.isInitialPriorRemoved());
}

TEST(PoseGraphAndExportTest, PostTunnelHuberIsam2RecaptureNoStall) {
  // Review Focus #3C: 80 keyframes total:
  //   0..19: open sky with Fix (verifies initial PriorFactor removal after 5 Fixes)
  //   20..69: 50 m tunnel outage accumulating 1.5 m LIO drift (+0.03 m/kf along X)
  //   70..79: exit tunnel with verified recapture batch + normal Fixes -> Huber(2.8) + forced
  //           relinearization must pull terminal pose to < 0.05 m residual (NO Cauchy stall!).
  PoseGraphConfig cfg;
  cfg.huber_k = 2.8;
  cfg.prior_removal_rtk_count = 5;
  PoseGraphManager pg(cfg);

  const Eigen::Vector3d lever_arm(0.15, 0.0, 0.35);

  // Pre-init 4 keyframes then initialize with identity T_map_odom
  for (int i = 0; i < 4; ++i) {
    pg.addPreInitKeyframe(i * 1.0, gtsam::Pose3(gtsam::Rot3::Identity(), gtsam::Point3(i * 1.0, 0.0, 0.45)));
  }
  pg.initializeGraph(gtsam::Pose3::Identity());
  ASSERT_TRUE(pg.isInitialized());
  EXPECT_FALSE(pg.isInitialPriorRemoved());

  // Keyframes 0..3 get initial Fixes
  for (size_t i = 0; i < 4; ++i) {
    pg.addRtkFactor(RtkFactorRequest{
        i, Eigen::Vector3d(i * 1.0, 0.0, 0.45) + lever_arm, lever_arm,
        Eigen::Vector3d(0.02, 0.02, 0.04)});
  }

  // Keyframes 4..19: open sky Fix
  double odom_x = 3.0;
  for (int i = 4; i < 20; ++i) {
    odom_x += 1.0;
    const size_t kf = pg.addKeyframe(i * 1.0, gtsam::Pose3(gtsam::Rot3::Identity(), gtsam::Point3(odom_x, 0.0, 0.45)));
    pg.addRtkFactor(RtkFactorRequest{
        kf, Eigen::Vector3d(i * 1.0, 0.0, 0.45) + lever_arm, lever_arm,
        Eigen::Vector3d(0.02, 0.02, 0.04)});
  }
  EXPECT_TRUE(pg.isInitialPriorRemoved());

  // Keyframes 20..69: 50 m tunnel outage, LIO drifts +0.03 m/step -> total +1.5 m drift in X
  for (int i = 20; i < 70; ++i) {
    odom_x += 1.03;
    pg.addKeyframe(i * 1.0, gtsam::Pose3(gtsam::Rot3::Identity(), gtsam::Point3(odom_x, 0.0, 0.45)));
  }
  const gtsam::Pose3 drifted_end = pg.keyframeEstimate(69);
  EXPECT_GT(std::fabs(drifted_end.translation().x() - 69.0), 1.3);

  // Keyframes 70..74: exit tunnel -> collect 5 recapture batch factors
  std::vector<RtkFactorRequest> recap_batch;
  for (int i = 70; i < 75; ++i) {
    odom_x += 1.0;
    const size_t kf = pg.addKeyframe(i * 1.0, gtsam::Pose3(gtsam::Rot3::Identity(), gtsam::Point3(odom_x, 0.0, 0.45)));
    recap_batch.push_back(RtkFactorRequest{
        kf, Eigen::Vector3d(i * 1.0, 0.0, 0.45) + lever_arm, lever_arm,
        Eigen::Vector3d(0.02, 0.02, 0.04)});
  }
  pg.addRtkRecaptureBatch(recap_batch);

  // Keyframes 75..79: continue normal Fixes
  for (int i = 75; i < 80; ++i) {
    odom_x += 1.0;
    const size_t kf = pg.addKeyframe(i * 1.0, gtsam::Pose3(gtsam::Rot3::Identity(), gtsam::Point3(odom_x, 0.0, 0.45)));
    pg.addRtkFactor(RtkFactorRequest{
        kf, Eigen::Vector3d(i * 1.0, 0.0, 0.45) + lever_arm, lever_arm,
        Eigen::Vector3d(0.02, 0.02, 0.04)});
  }

  const gtsam::Pose3 recovered = pg.keyframeEstimate(79);
  const Eigen::Vector3d gt_79(79.0, 0.0, 0.45);
  EXPECT_LT((recovered.translation() - gt_79).norm(), 0.05);
}

TEST(PoseGraphAndExportTest, GravityAttitudeFactorPreventsMapTilt) {
  // 50 m straight path with heavy +/- 0.25 m vertical RTK noise and 0.35 m lever arm;
  // Pose3AttitudeFactor must keep roll/pitch within < 1.0 deg on every keyframe.
  PoseGraphConfig cfg;
  cfg.enable_attitude_factor = true;
  cfg.attitude_sigma_rad = 0.5 * M_PI / 180.0;
  PoseGraphManager pg(cfg);

  const Eigen::Vector3d lever_arm(0.15, 0.0, 0.35);
  pg.addPreInitKeyframe(0.0, gtsam::Pose3::Identity());
  pg.initializeGraph(gtsam::Pose3::Identity());
  ASSERT_TRUE(pg.isInitialized());

  for (int i = 1; i <= 50; ++i) {
    const gtsam::Pose3 odom_p(gtsam::Rot3::Identity(), gtsam::Point3(i * 1.0, 0.0, 0.0));
    const size_t kf = pg.addKeyframe(i * 1.0, odom_p);
    // Deliberately inject asymmetric vertical RTK ramp/noise (+0.25 m)
    const double z_noise = (i % 2 == 0) ? 0.25 : -0.25;
    pg.addRtkFactor(RtkFactorRequest{
        kf, Eigen::Vector3d(i * 1.0, 0.0, z_noise) + lever_arm, lever_arm,
        Eigen::Vector3d(0.02, 0.02, 0.04)});
  }

  EXPECT_NEAR(pg.keyframeEstimate(50).translation().x(), 50.0, 0.2);
  for (size_t i = 0; i <= 50; ++i) {
    const gtsam::Vector3 ypr = pg.keyframeEstimate(i).rotation().ypr();
    EXPECT_LT(std::fabs(ypr(1)), 1.0 * M_PI / 180.0) << "Pitch tilted at kf=" << i;
    EXPECT_LT(std::fabs(ypr(2)), 1.0 * M_PI / 180.0) << "Roll tilted at kf=" << i;
  }
}

TEST(PoseGraphAndExportTest, DenseOfflineBackfillAndEnuOriginExport) {
  // Review Focus #5: Pre-init 3 m buffer + subsequent 5 m walk -> batch LM offline export
  // must include pre-init t=0.0 timestamps, strictly monotonic timestamps, exact T_imu_eval_base
  // offset, and valid enu_origin.json.
  PoseGraphManager pg;
  const gtsam::Pose3 T_map_odom_gt(gtsam::Rot3::Rz(M_PI / 2.0), gtsam::Point3(10.0, 20.0, 1.0));
  const gtsam::Pose3 T_imu_eval_base(gtsam::Rot3::Identity(), gtsam::Point3(0.0, 0.0, -0.40));
  const Eigen::Vector3d lever_arm(0.0, 0.0, 0.25);

  // 0.0 .. 3.0 s pre-init at 10 Hz dense (31 frames), keyframes every 1.0 s
  for (int step = 0; step <= 30; ++step) {
    const double t = step * 0.1;
    const gtsam::Pose3 T_odom_imu(gtsam::Rot3::Identity(), gtsam::Point3(t, 0.0, 0.0));
    if (step % 10 == 0) {
      pg.addPreInitKeyframe(t, T_odom_imu);
    }
    pg.recordDenseOdom(t, T_odom_imu);
  }

  pg.initializeGraph(T_map_odom_gt);

  // Add RTK factors to backfilled keyframes and post-init keyframes up to t = 5.0 s
  for (size_t kf = 0; kf < pg.keyframeCount(); ++kf) {
    const auto T_map_imu = T_map_odom_gt.compose(pg.keyframes()[kf].T_odom_imu);
    pg.addRtkFactor(RtkFactorRequest{
        kf, T_map_imu.translation() + T_map_imu.rotation().matrix() * lever_arm,
        lever_arm, Eigen::Vector3d(0.02, 0.02, 0.04)});
  }
  for (int step = 31; step <= 50; ++step) {
    const double t = step * 0.1;
    const gtsam::Pose3 T_odom_imu(gtsam::Rot3::Identity(), gtsam::Point3(t, 0.0, 0.0));
    if (step % 10 == 0) {
      const size_t kf = pg.addKeyframe(t, T_odom_imu);
      const auto T_map_imu = T_map_odom_gt.compose(T_odom_imu);
      pg.addRtkFactor(RtkFactorRequest{
          kf, T_map_imu.translation() + T_map_imu.rotation().matrix() * lever_arm,
          lever_arm, Eigen::Vector3d(0.02, 0.02, 0.04)});
    }
    pg.recordDenseOdom(t, T_odom_imu);
  }

  const gtsam::Values batch_opt = pg.optimizeOfflineBatch();
  const fs::path tmp_dir = fs::temp_directory_path() / "rtk_slam_test_export";
  fs::remove_all(tmp_dir);
  fs::create_directories(tmp_dir);

  ASSERT_TRUE(TrajectoryExporter::writeEnuOriginJson(tmp_dir.string(), 48.7758, 9.1829, 250.5));
  ASSERT_TRUE(TrajectoryExporter::writeOfflineTrajectory(
      tmp_dir.string(), pg.denseOdomHistory(), batch_opt, pg.keyframes(), T_imu_eval_base));

  // Verify enu_origin.json matches rtk-slam-eval array format [lat, lon, alt]
  std::ifstream jf(tmp_dir / "enu_origin.json");
  ASSERT_TRUE(jf.is_open());
  std::string json_str((std::istreambuf_iterator<char>(jf)), std::istreambuf_iterator<char>());
  EXPECT_NE(json_str.find("["), std::string::npos);
  EXPECT_NE(json_str.find("48.7758"), std::string::npos);
  EXPECT_NE(json_str.find("9.1829"), std::string::npos);
  EXPECT_NE(json_str.find("250.5"), std::string::npos);

  // Verify traj_offline.txt has all 51 dense poses (including pre-init t=0.0!), monotonic, exact frame offset
  std::ifstream tf(tmp_dir / "traj_offline.txt");
  ASSERT_TRUE(tf.is_open());
  std::string line;
  std::vector<double> stamps;
  Eigen::Vector3d first_pos = Eigen::Vector3d::Zero();
  while (std::getline(tf, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream iss(line);
    double ts, x, y, z, qx, qy, qz, qw;
    ASSERT_TRUE(static_cast<bool>(iss >> ts >> x >> y >> z >> qx >> qy >> qz >> qw));
    if (!stamps.empty()) {
      EXPECT_GT(ts, stamps.back());
    } else {
      first_pos << x, y, z;
    }
    stamps.push_back(ts);
  }
  ASSERT_EQ(stamps.size(), 51u);
  EXPECT_NEAR(stamps.front(), 0.0, 1e-6);
  EXPECT_NEAR(stamps.back(), 5.0, 1e-6);

  // At t=0, T_map_eval = T_map_odom_gt * I * T_imu_eval_base -> (10.0, 20.0, 1.0 - 0.40 = 0.60)
  EXPECT_LT((first_pos - Eigen::Vector3d(10.0, 20.0, 0.60)).norm(), 0.02);

  fs::remove_all(tmp_dir);
}
