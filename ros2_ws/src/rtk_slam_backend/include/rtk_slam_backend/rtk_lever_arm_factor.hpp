#pragma once

#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace rtk_slam {

// Unary factor measuring RTK antenna position in map (ENU) frame from keyframe IMU Pose3:
//   r(X) = (p + R * lever_arm_eff) - measured_enu
class RtkLeverArmFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
 public:
  RtkLeverArmFactor(
      gtsam::Key key,
      const gtsam::Point3& measured_enu,
      const gtsam::Point3& lever_arm_eff,
      const gtsam::SharedNoiseModel& model);

  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose,
      boost::optional<gtsam::Matrix&> H = boost::none) const override;

  const gtsam::Point3& measured() const { return measured_enu_; }
  const gtsam::Point3& leverArm() const { return lever_arm_eff_; }

 private:
  gtsam::Point3 measured_enu_;
  gtsam::Point3 lever_arm_eff_;
};

}  // namespace rtk_slam
