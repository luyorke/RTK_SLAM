#pragma once

#include <Eigen/Core>
#include <gtsam/geometry/Pose3.h>
#include <deque>
#include <optional>
#include <vector>

namespace rtk_slam {

struct InitConfig {
  double min_travel_m = 3.0;
  size_t min_samples = 10;
  size_t max_window_samples = 80;
  double min_sample_spacing_m = 0.10;
  double max_rmse_xy = 0.15;
  Eigen::Vector3d lever_arm_imu = Eigen::Vector3d::Zero();
};

struct InitSample {
  gtsam::Pose3 T_odom_imu;
  Eigen::Vector3d rtk_enu;
};

class GlobalInitializer {
 public:
  explicit GlobalInitializer(const InitConfig& config = InitConfig());

  bool addSample(const gtsam::Pose3& T_odom_imu, const Eigen::Vector3d& rtk_enu);
  std::optional<gtsam::Pose3> tryInitialize(std::vector<size_t>* inliers = nullptr);
  size_t sampleCount() const { return samples_.size(); }
  double travelDistance() const;
  void reset();

 private:
  InitConfig config_;
  std::deque<InitSample> samples_;
};

}  // namespace rtk_slam
