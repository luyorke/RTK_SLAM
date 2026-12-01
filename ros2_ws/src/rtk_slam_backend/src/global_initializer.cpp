#include "rtk_slam_backend/global_initializer.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numeric>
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

std::optional<gtsam::Pose3> GlobalInitializer::tryInitialize(std::vector<size_t>* inliers) {
  if (inliers) {
    inliers->clear();
  }
  if (samples_.size() < config_.min_samples || travelDistance() < config_.min_travel_m) {
    return std::nullopt;
  }

  const size_t n = samples_.size();
  std::vector<Eigen::Vector3d> ant_odom;
  ant_odom.reserve(n);

  for (const auto& s : samples_) {
    ant_odom.push_back(s.T_odom_imu.transformFrom(config_.lever_arm_imu));
  }
  auto fit = [&](const std::vector<size_t>& ids) -> std::optional<gtsam::Pose3> {
    Eigen::Vector2d mean_u = Eigen::Vector2d::Zero(), mean_v = Eigen::Vector2d::Zero();
    for (size_t i : ids) {
      mean_u += ant_odom[i].head<2>();
      mean_v += samples_[i].rtk_enu.head<2>();
    }
    mean_u /= ids.size();
    mean_v /= ids.size();
    double cos_acc = 0.0, sin_acc = 0.0, spread_sq = 0.0;
    for (size_t i : ids) {
      const Eigen::Vector2d du = ant_odom[i].head<2>() - mean_u;
      const Eigen::Vector2d dv = samples_[i].rtk_enu.head<2>() - mean_v;
      cos_acc += du.dot(dv);
      sin_acc += du.x() * dv.y() - du.y() * dv.x();
      spread_sq += du.squaredNorm();
    }
    if (spread_sq < 1e-4) {
      return std::nullopt;
    }
    const double yaw = std::atan2(sin_acc, cos_acc);
    const Eigen::Rotation2Dd rotation(yaw);
    const Eigen::Vector2d t = mean_v - rotation * mean_u;
    std::vector<double> dz;
    double sq_err_xy = 0.0;
    for (size_t i : ids) {
      sq_err_xy += (rotation * ant_odom[i].head<2>() + t - samples_[i].rtk_enu.head<2>()).squaredNorm();
      dz.push_back(samples_[i].rtk_enu.z() - ant_odom[i].z());
    }
    if (std::sqrt(sq_err_xy / ids.size()) > config_.max_rmse_xy) {
      return std::nullopt;
    }
    auto median = dz.begin() + dz.size() / 2;
    std::nth_element(dz.begin(), median, dz.end());
    return gtsam::Pose3(gtsam::Rot3::Rz(yaw), gtsam::Point3(t.x(), t.y(), *median));
  };

  std::vector<size_t> best_ids(n);
  std::iota(best_ids.begin(), best_ids.end(), size_t{0});
  auto result = fit(best_ids);
  if (!result) {
    best_ids.clear();
    const size_t min_inliers = std::max(config_.min_samples, (3 * n + 3) / 4);
    const double tolerance = 2.0 * config_.max_rmse_xy;
    // The bounded initialization window is small. Enumerating pairs gives a reproducible consensus.
    for (size_t i = 0; i < n; ++i) {
      for (size_t j = i + 1; j < n; ++j) {
        const Eigen::Vector2d u = ant_odom[j].head<2>() - ant_odom[i].head<2>();
        const Eigen::Vector2d v = samples_[j].rtk_enu.head<2>() - samples_[i].rtk_enu.head<2>();
        if (u.norm() < 0.5 * config_.min_travel_m || std::abs(u.norm() - v.norm()) > 2.0 * tolerance) {
          continue;
        }
        const Eigen::Rotation2Dd rotation(std::atan2(u.x() * v.y() - u.y() * v.x(), u.dot(v)));
        const Eigen::Vector2d t = samples_[i].rtk_enu.head<2>() - rotation * ant_odom[i].head<2>();
        std::vector<size_t> ids;
        for (size_t k = 0; k < n; ++k) {
          if ((rotation * ant_odom[k].head<2>() + t - samples_[k].rtk_enu.head<2>()).norm() <= tolerance) {
            ids.push_back(k);
          }
        }
        if (ids.size() < min_inliers || ids.size() <= best_ids.size()) {
          continue;
        }
        const auto first = samples_[ids.front()].T_odom_imu.translation();
        if (std::none_of(ids.begin(), ids.end(), [&](size_t k) {
              return (samples_[k].T_odom_imu.translation() - first).head<2>().norm() >= config_.min_travel_m;
            })) {
          continue;
        }
        if (auto refined = fit(ids)) {
          result = refined;
          best_ids = std::move(ids);
        }
      }
    }
  }
  if (inliers && result) {
    *inliers = std::move(best_ids);
  }
  return result;
}

void GlobalInitializer::reset() {
  samples_.clear();
}

}  // namespace rtk_slam
