#include "rtk_slam_backend/rtk_lever_arm_factor.hpp"

#include <gtsam/base/Matrix.h>

namespace rtk_slam {

RtkLeverArmFactor::RtkLeverArmFactor(
    gtsam::Key key,
    const gtsam::Point3& measured_enu,
    const gtsam::Point3& lever_arm_eff,
    const gtsam::SharedNoiseModel& model)
    : gtsam::NoiseModelFactor1<gtsam::Pose3>(model, key),
      measured_enu_(measured_enu),
      lever_arm_eff_(lever_arm_eff) {}

gtsam::Vector RtkLeverArmFactor::evaluateError(
    const gtsam::Pose3& pose,
    boost::optional<gtsam::Matrix&> H) const {
  const gtsam::Matrix3 R = pose.rotation().matrix();
  const gtsam::Point3 predicted_ant = pose.translation() + R * lever_arm_eff_;

  if (H) {
    *H = gtsam::Matrix::Zero(3, 6);
    H->block<3, 3>(0, 0) = -R * gtsam::skewSymmetric(lever_arm_eff_);
    H->block<3, 3>(0, 3) = R;
  }

  return predicted_ant - measured_enu_;
}

}  // namespace rtk_slam
