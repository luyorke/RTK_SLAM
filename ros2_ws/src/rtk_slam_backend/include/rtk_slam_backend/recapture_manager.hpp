#pragma once

#include <Eigen/Core>
#include <gtsam/geometry/Pose3.h>
#include <vector>
#include "rtk_slam_backend/types.hpp"

namespace rtk_slam {

enum class GateDecision {
  kAcceptNormal = 0,
  kAcceptRecapture = 1,
  kReject = 2
};

struct RecaptureOutput {
  GateDecision decision = GateDecision::kReject;
  std::vector<RtkMeasurement> confirmed_batch;
};

struct RecaptureConfig {
  bool enable_outlier_gating = true;
  double jump_base_m = 0.30;
  double jump_rate_mps = 0.05;
  double chi2_thresh = 11.34;  // chi2(df=3, p=0.99)
  double outage_timeout_s = 5.0;
  size_t confirm_count = 5;
  double drift_ratio = 0.05;
  double drift_margin_m = 0.50;
  Eigen::Vector3d lever_arm_imu = Eigen::Vector3d::Zero();
};

class RecaptureManager {
 public:
  explicit RecaptureManager(const RecaptureConfig& config = RecaptureConfig());

  void seedAccepted(
      const RtkMeasurement& meas,
      const gtsam::Pose3& T_odom_imu,
      double cumulative_lio_dist);

  RecaptureOutput evaluate(
      const RtkMeasurement& meas,
      const gtsam::Pose3& T_map_odom,
      const gtsam::Pose3& T_odom_imu,
      const gtsam::Pose3& est_T_map_imu,
      const Eigen::Matrix<double, 6, 6>& pose_cov,
      double cumulative_lio_dist);

  void reset();
  std::vector<double> pendingStamps() const;

 private:
  struct Candidate {
    RtkMeasurement meas;
    gtsam::Pose3 T_odom_imu;
    double cumulative_lio_dist;
  };

  RecaptureConfig config_;
  bool has_last_accepted_ = false;
  RtkMeasurement last_accepted_rtk_;
  gtsam::Pose3 last_accepted_odom_ = gtsam::Pose3::Identity();
  double last_accepted_dist_ = 0.0;
  std::vector<Candidate> recapture_candidates_;
};

}  // namespace rtk_slam
