#pragma once

#include <Eigen/Core>
#include <GeographicLib/LocalCartesian.hpp>

namespace rtk_slam {

class GeoConverter {
 public:
  GeoConverter() = default;

  void setOrigin(double lat, double lon, double alt);
  bool isInitialized() const;
  Eigen::Vector3d forward(double lat, double lon, double alt) const;
  Eigen::Vector3d reverse(const Eigen::Vector3d& enu) const;
  Eigen::Vector3d originLla() const;

 private:
  bool initialized_ = false;
  Eigen::Vector3d origin_lla_ = Eigen::Vector3d::Zero();
  GeographicLib::LocalCartesian local_cartesian_;
};

}  // namespace rtk_slam
