#include "rtk_slam_backend/rtk_quality_gate.hpp"

#include <algorithm>
#include <cmath>

namespace rtk_slam {

namespace {
bool containsInt(const std::vector<int>& vec, int value) {
  return std::find(vec.begin(), vec.end(), value) != vec.end();
}
}  // namespace

RtkQualityGate::RtkQualityGate(const RtkGateConfig& config) : config_(config) {}

std::optional<RtkMeasurement> RtkQualityGate::filter(
    const RawNavSatInput& raw, const GeoConverter& geo) {
  if (!std::isfinite(raw.stamp) || !std::isfinite(raw.latitude) ||
      !std::isfinite(raw.longitude) || !std::isfinite(raw.altitude)) {
    return std::nullopt;
  }
  if (std::fabs(raw.latitude) > 90.0 || std::fabs(raw.longitude) > 180.0) {
    return std::nullopt;
  }
  if (raw.covariance_type == 0 || raw.covariance_type > 3) {
    return std::nullopt;
  }

  const double c_xx = raw.position_covariance[0];
  const double c_yy = raw.position_covariance[4];
  const double c_zz = raw.position_covariance[8];
  if (!std::isfinite(c_xx) || !std::isfinite(c_yy) || !std::isfinite(c_zz)) {
    return std::nullopt;
  }
  if (c_xx < 0.0 || c_yy < 0.0 || c_zz < 0.0) {
    return std::nullopt;
  }

  const double corrected_stamp = raw.stamp + config_.time_offset_gnss;
  if (has_last_stamp_ && corrected_stamp <= last_stamp_) {
    return std::nullopt;
  }

  const bool is_fix_status = containsInt(config_.fix_status_values, raw.status);
  const bool is_float_status = containsInt(config_.float_status_values, raw.status);
  if (!is_fix_status && !is_float_status) {
    return std::nullopt;
  }

  const double std_x = std::sqrt(c_xx);
  const double std_y = std::sqrt(c_yy);
  const double std_z = std::sqrt(c_zz);
  const double std_xy = std::max(std_x, std_y);

  RtkMeasurement out;
  out.stamp = corrected_stamp;
  out.lat = raw.latitude;
  out.lon = raw.longitude;
  out.alt = raw.altitude;

  if (is_fix_status && std_xy <= config_.fix_cov_max_xy) {
    out.tier = RtkTier::kFix;
    out.sigma.x() = std::max(std_x, config_.fix_sigma_xy_min);
    out.sigma.y() = std::max(std_y, config_.fix_sigma_xy_min);
    out.sigma.z() = std::max(std_z, config_.fix_sigma_z_min);
  } else if (config_.use_float && (is_float_status || is_fix_status) &&
             std_xy <= config_.float_cov_max_xy) {
    out.tier = RtkTier::kFloat;
    out.sigma.x() = std::max(config_.float_cov_scale * std_x, config_.float_sigma_xy_min);
    out.sigma.y() = std::max(config_.float_cov_scale * std_y, config_.float_sigma_xy_min);
    out.sigma.z() = std::max(config_.float_cov_scale * std_z, config_.float_sigma_z_min);
  } else {
    return std::nullopt;
  }

  if (geo.isInitialized()) {
    out.enu = geo.forward(raw.latitude, raw.longitude, raw.altitude);
  }

  has_last_stamp_ = true;
  last_stamp_ = corrected_stamp;
  return out;
}

}  // namespace rtk_slam
