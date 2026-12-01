#pragma once

#include <Eigen/Core>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <memory>
#include <optional>
#include <vector>
#include "rtk_slam_backend/types.hpp"

namespace rtk_slam {

struct PoseGraphConfig {
  double relinearize_threshold = 0.1;
  int relinearize_skip = 1;
  double odom_sigma_rot_rad = 0.01;
  double odom_sigma_trans_m = 0.02;
  double attitude_sigma_rad = 0.8 * M_PI / 180.0;
  double huber_k = 2.8;
  double loop_cauchy_k = 2.8;
  bool enable_attitude_factor = true;
  bool enable_robust_rtk_kernel = true;
  size_t prior_removal_rtk_count = 5;
  int recapture_extra_updates = 3;
};

struct KeyframeRecord {
  size_t id = 0;
  double stamp = 0.0;
  gtsam::Pose3 T_odom_imu = gtsam::Pose3::Identity();
  double travel_m = 0.0;
};

struct DenseOdomEntry {
  double stamp = 0.0;
  gtsam::Pose3 T_odom_imu = gtsam::Pose3::Identity();
  size_t parent_kf_id = 0;
};

struct RtkFactorRequest {
  size_t kf_id = 0;
  Eigen::Vector3d measured_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d lever_arm_eff = Eigen::Vector3d::Zero();
  Eigen::Vector3d sigma = Eigen::Vector3d(0.02, 0.02, 0.04);
};

class PoseGraphManager {
 public:
  explicit PoseGraphManager(const PoseGraphConfig& config = PoseGraphConfig());

  // Buffer keyframe before 4-DoF init succeeds (returns assigned keyframe id).
  size_t addPreInitKeyframe(double stamp, const gtsam::Pose3& T_odom_imu);

  // Record dense 10 Hz LIO pose associated with the current latest keyframe.
  void recordDenseOdom(double stamp, const gtsam::Pose3& T_odom_imu);

  // Build initial ISAM2 graph using T_map_odom, backfilling all pre-init keyframes.
  void initializeGraph(const gtsam::Pose3& T_map_odom);

  bool isInitialized() const { return initialized_; }

  // Add incremental keyframe after initialization.
  size_t addKeyframe(double stamp, const gtsam::Pose3& T_odom_imu);

  // Add single normal RTK factor.
  void addRtkFactor(const RtkFactorRequest& req);

  // Add verified post-outage recapture RTK batch with forced relinearization.
  void addRtkRecaptureBatch(const std::vector<RtkFactorRequest>& batch);

  // Add GICP loop closure factor with Cauchy robust kernel.
  void addLoopFactor(
      size_t from_kf,
      size_t to_kf,
      const gtsam::Pose3& rel_pose,
      const Eigen::Matrix<double, 6, 1>& sigmas);

  // Query state & diagnostics.
  gtsam::Pose3 latestMapToOdom() const { return T_map_odom_; }
  gtsam::Pose3 keyframeEstimate(size_t kf_id) const;
  Eigen::Matrix<double, 6, 6> marginalCovariance(size_t kf_id) const;
  size_t keyframeCount() const { return keyframes_.size(); }
  bool hasLoopSeparation(size_t from, size_t to, double min_time_s,
                         size_t min_gap, double min_travel_m) const;
  const std::vector<KeyframeRecord>& keyframes() const { return keyframes_; }
  const std::vector<DenseOdomEntry>& denseOdomHistory() const { return dense_history_; }
  bool isInitialPriorRemoved() const { return initial_prior_removed_; }
  size_t acceptedRtkCount() const { return accepted_rtk_count_; }

  // Run full Levenberg-Marquardt batch optimization over all keyframes (for traj_offline.txt).
  gtsam::Values optimizeOfflineBatch() const;

 private:
  void noteRtkGeometry(const RtkFactorRequest& req);
  void removePriorIfObservable(gtsam::ISAM2UpdateParams& params);
  PoseGraphConfig config_;
  bool initialized_ = false;
  gtsam::Pose3 T_map_odom_ = gtsam::Pose3::Identity();

  std::unique_ptr<gtsam::ISAM2> isam_;
  gtsam::NonlinearFactorGraph full_graph_;
  gtsam::Values current_estimate_;

  std::vector<KeyframeRecord> keyframes_;
  std::vector<DenseOdomEntry> dense_history_;

  bool has_initial_prior_ = false;
  bool initial_prior_removed_ = false;
  gtsam::FactorIndex initial_prior_isam_idx_ = 0;
  size_t initial_prior_full_idx_ = 0;
  size_t accepted_rtk_count_ = 0;
  Eigen::Vector2d first_antenna_xy_ = Eigen::Vector2d::Zero();
  double rtk_span_m_ = 0.0;
  size_t last_rtk_kf_id_ = 0;
};

}  // namespace rtk_slam
