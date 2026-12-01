#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <memory>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "fast_lio_utils.hpp"
#include "preprocess.h"

TEST(FastLioCustomizationTest, StaticImuWindowRejectsMotion) {
  const Eigen::Vector3d quiet_accel_variance = Eigen::Vector3d::Constant(0.001);
  const Eigen::Vector3d quiet_gyro_variance = Eigen::Vector3d::Constant(0.00001);
  EXPECT_TRUE(fast_lio::isStaticImuWindow(9.81, quiet_accel_variance, 0.008, quiet_gyro_variance));
  EXPECT_FALSE(fast_lio::isStaticImuWindow(9.81, quiet_accel_variance, 0.1, quiet_gyro_variance));
  EXPECT_FALSE(fast_lio::isStaticImuWindow(9.81, Eigen::Vector3d::Ones(), 0.008, quiet_gyro_variance));
}

TEST(FastLioCustomizationTest, PoseCovarianceUsesWorldPositionAndFixedRotationAxes) {
  Eigen::Matrix<double, 6, 6> local = Eigen::Matrix<double, 6, 6>::Zero();
  local.diagonal() << 1, 2, 3, 4, 5, 6;
  local(0, 3) = local(3, 0) = 0.3;
  const Eigen::Matrix3d R = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto cov = fast_lio::rosPoseCovariance(local, R);
  EXPECT_DOUBLE_EQ(cov(0, 0), 1);
  EXPECT_DOUBLE_EQ(cov(3, 3), 5);
  EXPECT_NEAR(cov(0, 4), 0.3, 1e-12);
  EXPECT_NEAR(cov(4, 0), 0.3, 1e-12);
}

TEST(FastLioCustomizationTest, SlopedStartupGravityAlignment) {
  constexpr double kG = 9.81;
  const double pitch = 5.0 * M_PI / 180.0;
  const double roll = 4.0 * M_PI / 180.0;

  // True body orientation wrt world (pitch 5 deg, roll 4 deg, yaw 0)
  const Eigen::Matrix3d R_world_body =
      (Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();

  // Accelerometer at rest measures specific force = R_world_body^T * (0, 0, +g)
  const Eigen::Vector3d mean_acc = R_world_body.transpose() * Eigen::Vector3d(0.0, 0.0, kG);

  const Eigen::Matrix3d R_align = fast_lio::computeGravityAlignmentRotation(mean_acc);

  // Gravity vector in body frame is -mean_acc.normalized() * g
  const Eigen::Vector3d g_odom = R_align * (-mean_acc.normalized() * kG);
  EXPECT_LT((g_odom - Eigen::Vector3d(0.0, 0.0, -kG)).norm(), 1e-4);

  // Yaw of R_align must be 0
  const double yaw = std::atan2(R_align(1, 0), R_align(0, 0));
  EXPECT_NEAR(yaw, 0.0, 1e-6);

  // Must be proper rotation matrix
  EXPECT_LT((R_align.transpose() * R_align - Eigen::Matrix3d::Identity()).norm(), 1e-9);
  EXPECT_NEAR(R_align.determinant(), 1.0, 1e-9);
}

TEST(FastLioCustomizationTest, GazeboVelodyneNoTimeFieldDeskewOff) {
  // Build a PointCloud2 identical to ros-humble-velodyne-gazebo-plugins:
  // fields = [x, y, z, intensity, ring] (NO 'time' field!)
  auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  msg->header.frame_id = "lidar_link";
  msg->height = 1;
  msg->width = 12;
  msg->is_bigendian = false;
  msg->is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(*msg);
  modifier.setPointCloud2Fields(
      5,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
      "ring", 1, sensor_msgs::msg::PointField::UINT16);
  modifier.resize(12);

  sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
  sensor_msgs::PointCloud2Iterator<float> iter_i(*msg, "intensity");
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_r(*msg, "ring");

  for (int i = 0; i < 12; ++i, ++iter_x, ++iter_y, ++iter_z, ++iter_i, ++iter_r) {
    const double angle = i * (2.0 * M_PI / 12.0);
    *iter_x = static_cast<float>(5.0 * std::cos(angle));
    *iter_y = static_cast<float>(5.0 * std::sin(angle));
    *iter_z = static_cast<float>(0.2 * (i % 4));
    *iter_i = 100.0f;
    *iter_r = static_cast<uint16_t>(i % 4);
  }

  Preprocess pre;
  pre.set(false, VELO16, 0.5, 1);
  pre.N_SCANS = 40;
  pre.deskew_enable = false;

  PointCloudXYZI::Ptr out(new PointCloudXYZI());
  pre.process(msg, out);

  // Every valid point beyond blind range must survive, with curvature == 0.0 (no synthetic azimuth sweep!)
  ASSERT_EQ(out->points.size(), 12u);
  for (size_t i = 0; i < out->points.size(); ++i) {
    EXPECT_FLOAT_EQ(out->points[i].curvature, 0.0f);
    const double angle = static_cast<double>(i) * (2.0 * M_PI / 12.0);
    EXPECT_NEAR(out->points[i].x, 5.0 * std::cos(angle), 1e-4);
    EXPECT_NEAR(out->points[i].y, 5.0 * std::sin(angle), 1e-4);
  }
}

TEST(FastLioCustomizationTest, BaseLinkTfComposition) {
  const Eigen::Matrix3d R_odom_imu =
      (Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(-0.1, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  const Eigen::Vector3d t_odom_imu(3.2, -1.5, 0.65);

  const Eigen::Matrix3d R_base_imu =
      Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d t_base_imu(0.12, -0.02, 0.18);

  const auto [R_odom_base, t_odom_base] =
      fast_lio::composeOdomToBase(R_odom_imu, t_odom_imu, R_base_imu, t_base_imu);

  // Verify T_odom_base * T_base_imu == T_odom_imu
  const Eigen::Matrix3d R_check = R_odom_base * R_base_imu;
  const Eigen::Vector3d t_check = R_odom_base * t_base_imu + t_odom_base;

  EXPECT_LT((R_check - R_odom_imu).norm(), 1e-9);
  EXPECT_LT((t_check - t_odom_imu).norm(), 1e-9);
}

TEST(FastLioCustomizationTest, Mid360OffsetTimePointCloud2Deskew) {
  // Exact PointCloud2 layout from rtk-slam-dataset /livox/points:
  // x,y,z,intensity (FLOAT32), tag,line,offset_time (UINT32, nanoseconds 0..100ms)
  auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  msg->header.frame_id = "livox_frame";
  msg->height = 1;
  msg->width = 5;
  msg->is_bigendian = false;
  msg->is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(*msg);
  modifier.setPointCloud2Fields(
      7,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
      "tag", 1, sensor_msgs::msg::PointField::UINT32,
      "line", 1, sensor_msgs::msg::PointField::UINT32,
      "offset_time", 1, sensor_msgs::msg::PointField::UINT32);
  modifier.resize(5);

  sensor_msgs::PointCloud2Iterator<float> ix(*msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iy(*msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iz(*msg, "z");
  sensor_msgs::PointCloud2Iterator<float> ii(*msg, "intensity");
  sensor_msgs::PointCloud2Iterator<uint32_t> itag(*msg, "tag");
  sensor_msgs::PointCloud2Iterator<uint32_t> iline(*msg, "line");
  sensor_msgs::PointCloud2Iterator<uint32_t> iot(*msg, "offset_time");

  const uint32_t tags[5] = {0u, 16u, 32u, 128u, 192u};  // tag 32 (0x20) is noise/dust
  const uint32_t ots[5] = {0u, 25000000u, 50000000u, 75000000u, 100000000u};
  for (int i = 0; i < 5; ++i, ++ix, ++iy, ++iz, ++ii, ++itag, ++iline, ++iot) {
    *ix = 4.0f + static_cast<float>(i);
    *iy = 1.0f;
    *iz = 0.5f;
    *ii = 50.0f;
    *itag = tags[i];
    *iline = static_cast<uint32_t>(i % 4);
    *iot = ots[i];
  }

  Preprocess pre;
  pre.set(false, MID360, 0.5, 1);
  pre.N_SCANS = 4;
  pre.time_unit = NS;
  pre.deskew_enable = true;

  PointCloudXYZI::Ptr out(new PointCloudXYZI());
  pre.process(msg, out);

  // 4 valid points (tag=32 filtered out), exact millisecond curvatures 0, 25, 75, 100 ms
  ASSERT_EQ(out->points.size(), 4u);
  EXPECT_NEAR(out->points[0].curvature, 0.0f, 1e-4f);
  EXPECT_NEAR(out->points[1].curvature, 25.0f, 1e-4f);
  EXPECT_NEAR(out->points[2].curvature, 75.0f, 1e-4f);
  EXPECT_NEAR(out->points[3].curvature, 100.0f, 1e-4f);
}
