#include "rtk_slam_backend/global_initializer.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace rtk_slam {

GlobalInitializer::GlobalInitializer(const InitConfig& config) : config_(config) {}

bool GlobalInitializer::addSample(const gtsam::Pose3& T_odom_imu, const Eigen::Vector3d& rtk_enu) {
  if (!samples_.empty() && config_.min_sample_spacing_m > 0.0) {
    const double step_xy =
        (T_odom_imu.translation() - samples_.back().T_odom_imu.translation()).head<2>().norm();
    if (step_xy < config_.min_sample_spacing_m) {
      return false;
    }
  }
  samples_.push_back(InitSample{T_odom_imu, rtk_enu});
  while (samples_.size() > config_.max_window_samples) {
    samples_.pop_front();
  }
  return true;
}

double GlobalInitializer::travelDistance() const {
  if (samples_.size() < 2) {
    return 0.0;
  }
  const Eigen::Vector2d p0 = samples_.front().T_odom_imu.translation().head<2>();
  double max_span = 0.0;
  for (const auto& s : samples_) {
    const double d = (s.T_odom_imu.translation().head<2>() - p0).norm();
    if (d > max_span) {
      max_span = d;
    }
  }
  return max_span;
}

std::optional<gtsam::Pose3> GlobalInitializer::tryInitialize() {
  if (samples_.size() < config_.min_samples || travelDistance() < config_.min_travel_m) {
    return std::nullopt;
  }

  const size_t n = samples_.size();
  std::vector<Eigen::Vector3d> ant_odom;
  ant_odom.reserve(n);

  Eigen::Vector2d mean_u = Eigen::Vector2d::Zero();
  Eigen::Vector2d mean_v = Eigen::Vector2d::Zero();

  for (const auto& s : samples_) {
    const Eigen::Vector3d a =
        s.T_odom_imu.translation() + s.T_odom_imu.rotation().matrix() * config_.lever_arm_imu;
    ant_odom.push_back(a);
    mean_u += a.head<2>();
    mean_v += s.rtk_enu.head<2>();
  }
  mean_u /= static_cast<double>(n);
  mean_v /= static_cast<double>(n);

  // Exact closed-form 2D Procrustes (proper SO(2) rotation, zero roll/pitch)
  double cos_acc = 0.0;
  double sin_acc = 0.0;
  double spread_sq = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d du = ant_odom[i].head<2>() - mean_u;
    const Eigen::Vector2d dv = samples_[i].rtk_enu.head<2>() - mean_v;
    cos_acc += du.x() * dv.x() + du.y() * dv.y();
    sin_acc += du.x() * dv.y() - du.y() * dv.x();
    spread_sq += du.squaredNorm();
  }

  if (spread_sq < 1e-4) {
    return std::nullopt;
  }

  const double yaw = std::atan2(sin_acc, cos_acc);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  Eigen::Matrix2d R2;
  R2 << c, -s, s, c;

  const Eigen::Vector2d t_xy = mean_v - R2 * mean_u;

  std::vector<double> dz;
  dz.reserve(n);
  double sq_err_xy = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d pred_xy = R2 * ant_odom[i].head<2>() + t_xy;
    sq_err_xy += (pred_xy - samples_[i].rtk_enu.head<2>()).squaredNorm();
    dz.push_back(samples_[i].rtk_enu.z() - ant_odom[i].z());
  }

  const double rmse_xy = std::sqrt(sq_err_xy / static_cast<double>(n));
  if (rmse_xy > config_.max_rmse_xy) {
    return std::nullopt;
  }

  std::nth_element(dz.begin(), dz.begin() + dz.size() / 2, dz.end());
  const double t_z = dz[dz.size() / 2];

  return gtsam::Pose3(gtsam::Rot3::Rz(yaw), gtsam::Point3(t_xy.x(), t_xy.y(), t_z));
}

void GlobalInitializer::reset() {
  samples_.clear();
}

}  // namespace rtk_slam
