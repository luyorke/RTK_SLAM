#include "rtk_slam_backend/recapture_manager.hpp"

#include <gtsam/base/Matrix.h>
#include <algorithm>
#include <cmath>

namespace rtk_slam {

namespace {

Eigen::Vector3d antennaInOdom(const gtsam::Pose3& T_odom_imu, const Eigen::Vector3d& lever_arm) {
  return T_odom_imu.translation() + T_odom_imu.rotation().matrix() * lever_arm;
}

double relativeIncrementError(
    const Eigen::Vector3d& z1_enu,
    const Eigen::Vector3d& z2_enu,
    const gtsam::Pose3& T_odom_1,
    const gtsam::Pose3& T_odom_2,
    const gtsam::Pose3& T_map_odom,
    const Eigen::Vector3d& lever_arm) {
  const Eigen::Vector3d dz_rtk = z2_enu - z1_enu;
  const Eigen::Vector3d da_odom =
      antennaInOdom(T_odom_2, lever_arm) - antennaInOdom(T_odom_1, lever_arm);
  const Eigen::Vector3d dz_lio_map = T_map_odom.rotation().matrix() * da_odom;
  return (dz_rtk - dz_lio_map).norm();
}

}  // namespace

RecaptureManager::RecaptureManager(const RecaptureConfig& config) : config_(config) {}

void RecaptureManager::seedAccepted(
    const RtkMeasurement& meas,
    const gtsam::Pose3& T_odom_imu,
    double cumulative_lio_dist) {
  has_last_accepted_ = true;
  last_accepted_rtk_ = meas;
  last_accepted_odom_ = T_odom_imu;
  last_accepted_dist_ = cumulative_lio_dist;
  recapture_candidates_.clear();
}

RecaptureOutput RecaptureManager::evaluate(
    const RtkMeasurement& meas,
    const gtsam::Pose3& T_map_odom,
    const gtsam::Pose3& T_odom_imu,
    const gtsam::Pose3& est_T_map_imu,
    const Eigen::Matrix<double, 6, 6>& pose_cov,
    double cumulative_lio_dist) {
  if (!config_.enable_outlier_gating) {
    seedAccepted(meas, T_odom_imu, cumulative_lio_dist);
    return {GateDecision::kAcceptNormal, {meas}};
  }

  if (!has_last_accepted_) {
    if (meas.tier == RtkTier::kFix) {
      seedAccepted(meas, T_odom_imu, cumulative_lio_dist);
      return {GateDecision::kAcceptNormal, {meas}};
    }
    return {GateDecision::kReject, {}};
  }

  const double dt_since_accepted = meas.stamp - last_accepted_rtk_.stamp;
  if (dt_since_accepted <= 0.0) {
    return {GateDecision::kReject, {}};
  }

  const Eigen::Matrix3d R_est = est_T_map_imu.rotation().matrix();
  const Eigen::Vector3d pred_ant_map =
      est_T_map_imu.translation() + R_est * config_.lever_arm_imu;
  const Eigen::Vector3d residual = pred_ant_map - meas.enu;

  // Case A: Normal tracking mode (no prolonged outage)
  if (dt_since_accepted <= config_.outage_timeout_s) {
    recapture_candidates_.clear();

    // Layer 2: Relative motion consistency check with lever-arm rotation in map frame
    const double inc_err = relativeIncrementError(
        last_accepted_rtk_.enu, meas.enu,
        last_accepted_odom_, T_odom_imu,
        T_map_odom, config_.lever_arm_imu);
    const double jump_thresh = config_.jump_base_m + config_.jump_rate_mps * dt_since_accepted;
    if (inc_err > jump_thresh) {
      return {GateDecision::kReject, {}};
    }

    // Layer 3: Mahalanobis chi-square gate against marginal pose covariance + RTK covariance
    Eigen::Matrix<double, 3, 6> J = Eigen::Matrix<double, 3, 6>::Zero();
    J.block<3, 3>(0, 0) = -R_est * gtsam::skewSymmetric(config_.lever_arm_imu);
    J.block<3, 3>(0, 3) = R_est;

    Eigen::Matrix3d S = J * pose_cov * J.transpose();
    S(0, 0) += meas.sigma.x() * meas.sigma.x();
    S(1, 1) += meas.sigma.y() * meas.sigma.y();
    S(2, 2) += meas.sigma.z() * meas.sigma.z();

    const Eigen::LDLT<Eigen::Matrix3d> ldlt(S);
    if (ldlt.info() != Eigen::Success) {
      return {GateDecision::kReject, {}};
    }
    const double d_maha_sq = residual.dot(ldlt.solve(residual));
    if (!std::isfinite(d_maha_sq) || d_maha_sq > config_.chi2_thresh) {
      return {GateDecision::kReject, {}};
    }

    seedAccepted(meas, T_odom_imu, cumulative_lio_dist);
    return {GateDecision::kAcceptNormal, {meas}};
  }

  // Case B: Outage / Recapture mode (dt_since_accepted > outage_timeout_s)
  if (meas.tier != RtkTier::kFix) {
    return {GateDecision::kReject, {}};
  }

  // Distance-bounded drift plausibility gate (blocks sustained Zone B NLOS spoofing)
  const double d_outage = std::max(0.0, cumulative_lio_dist - last_accepted_dist_);
  const double max_plausible_drift = config_.drift_ratio * d_outage + config_.drift_margin_m;
  if (residual.norm() > max_plausible_drift) {
    recapture_candidates_.clear();
    return {GateDecision::kReject, {}};
  }

  // Pairwise Layer 2 LIO consistency among consecutive recapture candidates
  if (!recapture_candidates_.empty()) {
    const auto& prev = recapture_candidates_.back();
    const double dt_cand = meas.stamp - prev.meas.stamp;
    const double inc_err = relativeIncrementError(
        prev.meas.enu, meas.enu,
        prev.T_odom_imu, T_odom_imu,
        T_map_odom, config_.lever_arm_imu);
    const double jump_thresh =
        config_.jump_base_m + config_.jump_rate_mps * std::max(0.0, dt_cand);
    if (dt_cand <= 0.0 || inc_err > jump_thresh) {
      recapture_candidates_.clear();
    }
  }

  recapture_candidates_.push_back(Candidate{meas, T_odom_imu, cumulative_lio_dist});

  if (recapture_candidates_.size() < config_.confirm_count) {
    return {GateDecision::kReject, {}};
  }

  std::vector<RtkMeasurement> confirmed;
  confirmed.reserve(recapture_candidates_.size());
  for (const auto& c : recapture_candidates_) {
    confirmed.push_back(c.meas);
  }
  const auto newest = recapture_candidates_.back();
  seedAccepted(newest.meas, newest.T_odom_imu, newest.cumulative_lio_dist);
  return {GateDecision::kAcceptRecapture, std::move(confirmed)};
}

std::vector<double> RecaptureManager::pendingStamps() const {
  std::vector<double> stamps;
  for (const auto& candidate : recapture_candidates_) {
    stamps.push_back(candidate.meas.stamp);
  }
  return stamps;
}

void RecaptureManager::reset() {
  has_last_accepted_ = false;
  recapture_candidates_.clear();
}

}  // namespace rtk_slam
