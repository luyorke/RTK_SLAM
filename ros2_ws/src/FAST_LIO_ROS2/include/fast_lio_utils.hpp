#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <utility>

namespace fast_lio {

inline bool isStaticImuWindow(double accel_norm, const Eigen::Vector3d& accel_variance,
                              double gyro_norm, const Eigen::Vector3d& gyro_variance) {
  const double accel_std_limit = 0.03 * accel_norm;
  return accel_norm > 1e-6 && std::isfinite(accel_norm) &&
      accel_variance.sum() <= accel_std_limit * accel_std_limit &&
      gyro_norm * gyro_norm + gyro_variance.sum() <= 0.05 * 0.05;
}

// IKFoM uses world-frame position increments and body-frame rotation increments.
// ROS expresses small rotation errors about fixed axes of the odometry frame.
inline Eigen::Matrix<double, 6, 6> rosPoseCovariance(
    const Eigen::Matrix<double, 6, 6>& state_cov, const Eigen::Matrix3d& R_odom_imu) {
  Eigen::Matrix<double, 6, 6> basis = Eigen::Matrix<double, 6, 6>::Identity();
  basis.bottomRightCorner<3, 3>() = R_odom_imu;
  return basis * state_cov * basis.transpose();
}

// Compute gravity-aligning rotation R_odom_imu (zero ZYX yaw) such that:
//   R_odom_imu * (-mean_acc.normalized() * g) == (0, 0, -g)^T
inline Eigen::Matrix3d computeGravityAlignmentRotation(const Eigen::Vector3d& mean_acc) {
  const double norm = mean_acc.norm();
  if (norm < 1e-6) {
    return Eigen::Matrix3d::Identity();
  }
  const Eigen::Vector3d up_body = mean_acc / norm;
  const Eigen::Vector3d up_world(0.0, 0.0, 1.0);
  const Eigen::Matrix3d R0 =
      Eigen::Quaterniond::FromTwoVectors(up_body, up_world).toRotationMatrix();
  const double yaw = std::atan2(R0(1, 0), R0(0, 0));
  const Eigen::Matrix3d Rz_neg_yaw =
      Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return Rz_neg_yaw * R0;
}

// Compose REP-105 legal TF T_odom_base = T_odom_imu * (T_base_imu)^-1
// where T_base_imu transforms points from imu_link into base_link.
inline std::pair<Eigen::Matrix3d, Eigen::Vector3d> composeOdomToBase(
    const Eigen::Matrix3d& R_odom_imu,
    const Eigen::Vector3d& t_odom_imu,
    const Eigen::Matrix3d& R_base_imu,
    const Eigen::Vector3d& t_base_imu) {
  const Eigen::Matrix3d R_odom_base = R_odom_imu * R_base_imu.transpose();
  const Eigen::Vector3d t_odom_base = t_odom_imu - R_odom_base * t_base_imu;
  return {R_odom_base, t_odom_base};
}

}  // namespace fast_lio
