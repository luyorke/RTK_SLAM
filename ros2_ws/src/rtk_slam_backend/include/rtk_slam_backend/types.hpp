#pragma once

#include <Eigen/Core>
#include <gtsam/geometry/Pose3.h>
#include <array>
#include <vector>

namespace rtk_slam {

enum class RtkTier {
  kReject = 0,
  kFloat = 1,
  kFix = 2
};

struct RawNavSatInput {
  double stamp = 0.0;
  int status = -1;
  unsigned char covariance_type = 0;  // sensor_msgs/NavSatFix::COVARIANCE_TYPE_UNKNOWN
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
  std::array<double, 9> position_covariance{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
};

struct RtkMeasurement {
  double stamp = 0.0;
  RtkTier tier = RtkTier::kReject;
  Eigen::Vector3d enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d sigma = Eigen::Vector3d::Zero();
  double lat = 0.0;
  double lon = 0.0;
  double alt = 0.0;
};

struct StampedPose {
  double stamp = 0.0;
  gtsam::Pose3 pose = gtsam::Pose3::Identity();
};

}  // namespace rtk_slam
