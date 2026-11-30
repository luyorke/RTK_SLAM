#include "rtk_slam_backend/geo_converter.hpp"

#include <stdexcept>

namespace rtk_slam {

void GeoConverter::setOrigin(double lat, double lon, double alt) {
  local_cartesian_.Reset(lat, lon, alt);
  origin_lla_ << lat, lon, alt;
  initialized_ = true;
}

bool GeoConverter::isInitialized() const {
  return initialized_;
}

Eigen::Vector3d GeoConverter::forward(double lat, double lon, double alt) const {
  if (!initialized_) {
    throw std::runtime_error("GeoConverter::forward called before setOrigin");
  }
  double x = 0.0, y = 0.0, z = 0.0;
  local_cartesian_.Forward(lat, lon, alt, x, y, z);
  return Eigen::Vector3d(x, y, z);
}

Eigen::Vector3d GeoConverter::reverse(const Eigen::Vector3d& enu) const {
  if (!initialized_) {
    throw std::runtime_error("GeoConverter::reverse called before setOrigin");
  }
  double lat = 0.0, lon = 0.0, alt = 0.0;
  local_cartesian_.Reverse(enu.x(), enu.y(), enu.z(), lat, lon, alt);
  return Eigen::Vector3d(lat, lon, alt);
}

Eigen::Vector3d GeoConverter::originLla() const {
  return origin_lla_;
}

}  // namespace rtk_slam
