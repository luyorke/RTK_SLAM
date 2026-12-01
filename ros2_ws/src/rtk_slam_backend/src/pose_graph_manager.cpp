#include "rtk_slam_backend/pose_graph_manager.hpp"

#include <gtsam/geometry/Unit3.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "rtk_slam_backend/rtk_lever_arm_factor.hpp"

namespace rtk_slam {

namespace {

inline gtsam::Symbol X(size_t id) {
  return gtsam::Symbol('x', id);
}

gtsam::SharedNoiseModel makeOdomNoise(const PoseGraphConfig& cfg) {
  gtsam::Vector6 sigmas;
  sigmas << cfg.odom_sigma_rot_rad, cfg.odom_sigma_rot_rad, cfg.odom_sigma_rot_rad,
      cfg.odom_sigma_trans_m, cfg.odom_sigma_trans_m, cfg.odom_sigma_trans_m;
  return gtsam::noiseModel::Diagonal::Sigmas(sigmas);
}

gtsam::SharedNoiseModel makeRtkNoise(const PoseGraphConfig& cfg, const Eigen::Vector3d& sigma) {
  auto base = gtsam::noiseModel::Diagonal::Sigmas(
      gtsam::Vector3(sigma.x(), sigma.y(), sigma.z()));
  if (!cfg.enable_robust_rtk_kernel) {
    return base;
  }
  return gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(cfg.huber_k), base);
}

void addAttitudeFactorIfEnabled(
    gtsam::NonlinearFactorGraph& graph,
    const PoseGraphConfig& cfg,
    size_t kf_id,
    const gtsam::Pose3& T_odom_imu) {
  if (!cfg.enable_attitude_factor) {
    return;
  }
  // Because odom is strictly gravity-aligned (+Z up), body-frame up direction is R_odom_imu^T * e_z.
  // Constraining R_map_imu * b_up == (0, 0, 1) locks Roll/Pitch while leaving Yaw completely free.
  const gtsam::Vector3 b_up =
      T_odom_imu.rotation().matrix().transpose() * gtsam::Vector3(0.0, 0.0, 1.0);
  auto att_noise = gtsam::noiseModel::Isotropic::Sigma(2, cfg.attitude_sigma_rad);
  graph.emplace_shared<gtsam::Pose3AttitudeFactor>(
      X(kf_id), gtsam::Unit3(0.0, 0.0, 1.0), att_noise, gtsam::Unit3(b_up));
}

}  // namespace

PoseGraphManager::PoseGraphManager(const PoseGraphConfig& config) : config_(config) {}

size_t PoseGraphManager::addPreInitKeyframe(double stamp, const gtsam::Pose3& T_odom_imu) {
  const size_t id = keyframes_.size();
  const double travel = id == 0 ? 0.0 : keyframes_.back().travel_m +
      (T_odom_imu.translation() - keyframes_.back().T_odom_imu.translation()).norm();
  keyframes_.push_back(KeyframeRecord{id, stamp, T_odom_imu, travel});
  return id;
}

bool PoseGraphManager::hasLoopSeparation(size_t from, size_t to, double min_time_s,
                                        size_t min_gap, double min_travel_m) const {
  return from < to && to < keyframes_.size() && to - from >= min_gap &&
      keyframes_[to].stamp - keyframes_[from].stamp >= min_time_s &&
      keyframes_[to].travel_m - keyframes_[from].travel_m >= min_travel_m;
}

void PoseGraphManager::recordDenseOdom(double stamp, const gtsam::Pose3& T_odom_imu) {
  const size_t parent_id = keyframes_.empty() ? 0 : (keyframes_.size() - 1);
  dense_history_.push_back(DenseOdomEntry{stamp, T_odom_imu, parent_id});
}

void PoseGraphManager::initializeGraph(const gtsam::Pose3& T_map_odom) {
  if (keyframes_.empty()) {
    throw std::runtime_error("PoseGraphManager::initializeGraph called with no keyframes");
  }

  gtsam::ISAM2Params params;
  params.relinearizeThreshold = config_.relinearize_threshold;
  params.relinearizeSkip = config_.relinearize_skip;
  params.enablePartialRelinearizationCheck = true;
  isam_ = std::make_unique<gtsam::ISAM2>(params);

  full_graph_ = gtsam::NonlinearFactorGraph();
  gtsam::NonlinearFactorGraph init_factors;
  gtsam::Values init_values;

  T_map_odom_ = T_map_odom;

  // Weak anchor on X(0) until enough RTK factors constrain the global gauge
  gtsam::Vector6 weak_prior_sigmas;
  weak_prior_sigmas << 0.25, 0.25, 0.25, 0.50, 0.50, 0.50;
  auto weak_prior_noise = gtsam::noiseModel::Diagonal::Sigmas(weak_prior_sigmas);
  const gtsam::Pose3 first_map_pose = T_map_odom_.compose(keyframes_[0].T_odom_imu);
  init_factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(0), first_map_pose, weak_prior_noise);

  const auto odom_noise = makeOdomNoise(config_);
  for (size_t i = 0; i < keyframes_.size(); ++i) {
    const gtsam::Pose3 map_pose = T_map_odom_.compose(keyframes_[i].T_odom_imu);
    init_values.insert(X(i), map_pose);
    addAttitudeFactorIfEnabled(init_factors, config_, i, keyframes_[i].T_odom_imu);
    if (i > 0) {
      const gtsam::Pose3 rel = keyframes_[i - 1].T_odom_imu.between(keyframes_[i].T_odom_imu);
      init_factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(i - 1), X(i), rel, odom_noise);
    }
  }

  initial_prior_full_idx_ = 0;
  full_graph_.push_back(init_factors);

  const gtsam::ISAM2Result res = isam_->update(init_factors, init_values);
  has_initial_prior_ = true;
  initial_prior_removed_ = false;
  initial_prior_isam_idx_ = res.newFactorsIndices.at(0);

  current_estimate_ = isam_->calculateEstimate();
  const size_t last_id = keyframes_.size() - 1;
  T_map_odom_ = current_estimate_.at<gtsam::Pose3>(X(last_id))
                    .compose(keyframes_[last_id].T_odom_imu.inverse());
  initialized_ = true;
}

size_t PoseGraphManager::addKeyframe(double stamp, const gtsam::Pose3& T_odom_imu) {
  if (!initialized_) {
    return addPreInitKeyframe(stamp, T_odom_imu);
  }

  const size_t id = keyframes_.size();
  const gtsam::Pose3 rel = keyframes_.back().T_odom_imu.between(T_odom_imu);
  const gtsam::Pose3 pred_map = current_estimate_.at<gtsam::Pose3>(X(id - 1)).compose(rel);

  gtsam::NonlinearFactorGraph new_factors;
  gtsam::Values new_values;
  new_values.insert(X(id), pred_map);
  new_factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      X(id - 1), X(id), rel, makeOdomNoise(config_));
  addAttitudeFactorIfEnabled(new_factors, config_, id, T_odom_imu);

  full_graph_.push_back(new_factors);
  isam_->update(new_factors, new_values);
  addPreInitKeyframe(stamp, T_odom_imu);
  current_estimate_ = isam_->calculateEstimate();
  T_map_odom_ = current_estimate_.at<gtsam::Pose3>(X(id)).compose(T_odom_imu.inverse());
  return id;
}

void PoseGraphManager::noteRtkGeometry(const RtkFactorRequest& req) {
  const Eigen::Vector2d xy = keyframes_[req.kf_id].T_odom_imu
      .transformFrom(req.lever_arm_eff).head<2>();
  if (accepted_rtk_count_ == 0) first_antenna_xy_ = xy;
  rtk_span_m_ = std::max(rtk_span_m_, (xy - first_antenna_xy_).norm());
  ++accepted_rtk_count_;
}

void PoseGraphManager::removePriorIfObservable(gtsam::ISAM2UpdateParams& params) {
  // Gravity fixes tilt. Distinct antenna positions are required to determine yaw.
  if (config_.enable_attitude_factor && has_initial_prior_ && !initial_prior_removed_ &&
      rtk_span_m_ >= 0.5 && accepted_rtk_count_ >= config_.prior_removal_rtk_count) {
    params.removeFactorIndices.push_back(initial_prior_isam_idx_);
    full_graph_.remove(initial_prior_full_idx_);
    initial_prior_removed_ = true;
  }
}

void PoseGraphManager::addRtkFactor(const RtkFactorRequest& req) {
  if (!initialized_ || req.kf_id >= keyframes_.size()) {
    return;
  }

  gtsam::NonlinearFactorGraph new_factors;
  new_factors.emplace_shared<RtkLeverArmFactor>(
      X(req.kf_id),
      gtsam::Point3(req.measured_enu),
      gtsam::Point3(req.lever_arm_eff),
      makeRtkNoise(config_, req.sigma));

  full_graph_.push_back(new_factors);
  noteRtkGeometry(req);
  last_rtk_kf_id_ = std::max(last_rtk_kf_id_, req.kf_id);

  gtsam::ISAM2UpdateParams update_params;
  removePriorIfObservable(update_params);

  isam_->update(new_factors, gtsam::Values(), update_params);
  current_estimate_ = isam_->calculateEstimate();

  const size_t last_id = keyframes_.size() - 1;
  T_map_odom_ = current_estimate_.at<gtsam::Pose3>(X(last_id))
                    .compose(keyframes_[last_id].T_odom_imu.inverse());
}

void PoseGraphManager::addRtkRecaptureBatch(const std::vector<RtkFactorRequest>& batch) {
  if (!initialized_ || batch.empty()) {
    return;
  }

  gtsam::NonlinearFactorGraph new_factors;
  size_t max_kf = last_rtk_kf_id_;
  for (const auto& req : batch) {
    if (req.kf_id >= keyframes_.size()) {
      continue;
    }
    new_factors.emplace_shared<RtkLeverArmFactor>(
        X(req.kf_id),
        gtsam::Point3(req.measured_enu),
        gtsam::Point3(req.lever_arm_eff),
        makeRtkNoise(config_, req.sigma));
    noteRtkGeometry(req);
    max_kf = std::max(max_kf, req.kf_id);
  }
  if (new_factors.empty()) {
    return;
  }

  full_graph_.push_back(new_factors);

  gtsam::ISAM2UpdateParams update_params;
  removePriorIfObservable(update_params);

  // Force relinearization across all keyframes since the last accepted RTK Fix
  gtsam::FastList<gtsam::Key> reelim_keys;
  for (size_t k = last_rtk_kf_id_; k <= max_kf && k < keyframes_.size(); ++k) {
    reelim_keys.push_back(X(k));
  }
  update_params.extraReelimKeys = reelim_keys;
  update_params.force_relinearize = true;

  isam_->update(new_factors, gtsam::Values(), update_params);

  // Additional IRLS/relinearization passes so Huber pulls back large post-tunnel drift cleanly
  gtsam::ISAM2UpdateParams relin_only;
  relin_only.extraReelimKeys = reelim_keys;
  relin_only.force_relinearize = true;
  for (int iter = 0; iter < config_.recapture_extra_updates; ++iter) {
    isam_->update(gtsam::NonlinearFactorGraph(), gtsam::Values(), relin_only);
  }

  last_rtk_kf_id_ = max_kf;
  current_estimate_ = isam_->calculateEstimate();

  const size_t last_id = keyframes_.size() - 1;
  T_map_odom_ = current_estimate_.at<gtsam::Pose3>(X(last_id))
                    .compose(keyframes_[last_id].T_odom_imu.inverse());
}

void PoseGraphManager::addLoopFactor(
    size_t from_kf,
    size_t to_kf,
    const gtsam::Pose3& rel_pose,
    const Eigen::Matrix<double, 6, 1>& sigmas) {
  if (!initialized_ || from_kf >= keyframes_.size() || to_kf >= keyframes_.size()) {
    return;
  }

  auto base_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
  auto robust_noise = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Cauchy::Create(config_.loop_cauchy_k), base_noise);

  gtsam::NonlinearFactorGraph new_factors;
  new_factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
      X(from_kf), X(to_kf), rel_pose, robust_noise);

  full_graph_.push_back(new_factors);
  isam_->update(new_factors, gtsam::Values());
  isam_->update();
  current_estimate_ = isam_->calculateEstimate();

  const size_t last_id = keyframes_.size() - 1;
  T_map_odom_ = current_estimate_.at<gtsam::Pose3>(X(last_id))
                    .compose(keyframes_[last_id].T_odom_imu.inverse());
}

gtsam::Pose3 PoseGraphManager::keyframeEstimate(size_t kf_id) const {
  if (!initialized_ || !current_estimate_.exists(X(kf_id))) {
    return gtsam::Pose3::Identity();
  }
  return current_estimate_.at<gtsam::Pose3>(X(kf_id));
}

Eigen::Matrix<double, 6, 6> PoseGraphManager::marginalCovariance(size_t kf_id) const {
  if (!initialized_ || !isam_ || !current_estimate_.exists(X(kf_id))) {
    return Eigen::Matrix<double, 6, 6>::Identity() * 0.25;
  }
  try {
    return isam_->marginalCovariance(X(kf_id));
  } catch (...) {
    return Eigen::Matrix<double, 6, 6>::Identity() * 0.25;
  }
}

gtsam::Values PoseGraphManager::optimizeOfflineBatch() const {
  if (!initialized_ || full_graph_.empty()) {
    return gtsam::Values();
  }
  gtsam::LevenbergMarquardtParams lm_params;
  lm_params.maxIterations = 50;
  lm_params.relativeErrorTol = 1e-6;
  lm_params.absoluteErrorTol = 1e-6;
  return gtsam::LevenbergMarquardtOptimizer(full_graph_, current_estimate_, lm_params).optimize();
}

}  // namespace rtk_slam
