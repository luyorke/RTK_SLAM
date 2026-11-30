#pragma once

#include <Eigen/Core>
#include <gtsam/geometry/Pose3.h>
#include <deque>
#include <optional>
#include "rtk_slam_backend/types.hpp"

namespace rtk_slam {

class LioInterpolator {
 public:
  explicit LioInterpolator(size_t max_history = 2000);

  void addPose(double stamp, const gtsam::Pose3& T_odom_imu);
  std::optional<gtsam::Pose3> query(double stamp, double max_gap = 0.25) const;

  // Compute effective lever arm expressed in keyframe kf_stamp IMU frame:
  //   l_eff = delta_p_{k, rtk} + delta_R_{k, rtk} * lever_arm_imu
  // where delta_T_{k, rtk} = (T_odom_imu(kf_stamp))^-1 * T_odom_imu(rtk_stamp_corrected).
  std::optional<Eigen::Vector3d> computeEffectiveLeverArm(
      double kf_stamp,
      double rtk_stamp_corrected,
      const Eigen::Vector3d& lever_arm_imu,
      double max_kf_offset = 0.6,
      double max_interp_gap = 0.25) const;

  size_t size() const { return buffer_.size(); }

 private:
  size_t max_history_;
  std::deque<StampedPose> buffer_;
};

}  // namespace rtk_slam
