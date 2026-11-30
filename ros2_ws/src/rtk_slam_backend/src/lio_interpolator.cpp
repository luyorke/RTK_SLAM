#include "rtk_slam_backend/lio_interpolator.hpp"

#include <algorithm>
#include <cmath>

namespace rtk_slam {

LioInterpolator::LioInterpolator(size_t max_history) : max_history_(max_history) {}

void LioInterpolator::addPose(double stamp, const gtsam::Pose3& T_odom_imu) {
  if (!std::isfinite(stamp)) {
    return;
  }
  if (!buffer_.empty() && stamp <= buffer_.back().stamp) {
    return;
  }
  buffer_.push_back(StampedPose{stamp, T_odom_imu});
  while (buffer_.size() > max_history_) {
    buffer_.pop_front();
  }
}

std::optional<gtsam::Pose3> LioInterpolator::query(double stamp, double max_gap) const {
  if (buffer_.empty() || !std::isfinite(stamp)) {
    return std::nullopt;
  }
  if (stamp < buffer_.front().stamp - 1e-9 || stamp > buffer_.back().stamp + 1e-9) {
    return std::nullopt;
  }

  auto it = std::lower_bound(
      buffer_.begin(), buffer_.end(), stamp,
      [](const StampedPose& entry, double t) { return entry.stamp < t; });

  if (it == buffer_.end()) {
    if (std::fabs(buffer_.back().stamp - stamp) <= 1e-9) {
      return buffer_.back().pose;
    }
    return std::nullopt;
  }

  if (std::fabs(it->stamp - stamp) <= 1e-9) {
    return it->pose;
  }

  if (it == buffer_.begin()) {
    return std::nullopt;
  }

  const auto prev = std::prev(it);
  const double dt = it->stamp - prev->stamp;
  if (dt <= 0.0 || dt > max_gap) {
    return std::nullopt;
  }

  const double alpha = (stamp - prev->stamp) / dt;
  return prev->pose.interpolateRt(it->pose, alpha);
}

std::optional<Eigen::Vector3d> LioInterpolator::computeEffectiveLeverArm(
    double kf_stamp,
    double rtk_stamp_corrected,
    const Eigen::Vector3d& lever_arm_imu,
    double max_kf_offset,
    double max_interp_gap) const {
  if (std::fabs(rtk_stamp_corrected - kf_stamp) > max_kf_offset) {
    return std::nullopt;
  }
  const auto T_kf = query(kf_stamp, max_interp_gap);
  const auto T_rtk = query(rtk_stamp_corrected, max_interp_gap);
  if (!T_kf.has_value() || !T_rtk.has_value()) {
    return std::nullopt;
  }
  const gtsam::Pose3 delta_T = T_kf->between(*T_rtk);
  return delta_T.translation() + delta_T.rotation().matrix() * lever_arm_imu;
}

}  // namespace rtk_slam
