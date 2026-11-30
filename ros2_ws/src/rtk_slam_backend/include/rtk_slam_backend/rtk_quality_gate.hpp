#pragma once

#include <optional>
#include <vector>
#include "rtk_slam_backend/geo_converter.hpp"
#include "rtk_slam_backend/types.hpp"

namespace rtk_slam {

struct RtkGateConfig {
  std::vector<int> fix_status_values{2};
  std::vector<int> float_status_values{1, 0};
  double fix_sigma_xy_min = 0.02;
  double fix_sigma_z_min = 0.04;
  double float_sigma_xy_min = 0.50;
  double float_sigma_z_min = 1.00;
  double float_cov_scale = 2.0;
  bool use_float = true;
  double fix_cov_max_xy = 0.25;     // max std dev (m) to accept as Fix
  double float_cov_max_xy = 2.50;   // max std dev (m) to accept as Float
  double time_offset_gnss = 0.0;    // added to raw stamp: t_corrected = t_raw + time_offset_gnss
};

class RtkQualityGate {
 public:
  explicit RtkQualityGate(const RtkGateConfig& config = RtkGateConfig());

  // Validate, enforce monotonic timestamps, classify tier, apply covariance floor,
  // and project LLA -> ENU if geo is initialized (if not initialized, enu stays zero
  // and lat/lon/alt are populated so caller can initialize origin on Fix).
  std::optional<RtkMeasurement> filter(const RawNavSatInput& raw, const GeoConverter& geo);

  const RtkGateConfig& config() const { return config_; }

 private:
  RtkGateConfig config_;
  bool has_last_stamp_ = false;
  double last_stamp_ = 0.0;
};

}  // namespace rtk_slam
