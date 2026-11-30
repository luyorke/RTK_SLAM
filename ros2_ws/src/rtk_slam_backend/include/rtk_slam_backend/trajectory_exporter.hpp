#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/Values.h>
#include <fstream>
#include <string>
#include <vector>
#include "rtk_slam_backend/pose_graph_manager.hpp"

namespace rtk_slam {

class TrajectoryExporter {
 public:
  TrajectoryExporter() = default;
  ~TrajectoryExporter();

  bool openOnlineStream(const std::string& output_dir);
  void appendOnlinePose(
      double stamp,
      const gtsam::Pose3& T_map_imu,
      const gtsam::Pose3& T_imu_eval_base);
  void closeOnlineStream();

  static bool writeEnuOriginJson(
      const std::string& output_dir,
      double lat0,
      double lon0,
      double alt0);

  static bool writeOfflineTrajectory(
      const std::string& output_dir,
      const std::vector<DenseOdomEntry>& dense_entries,
      const gtsam::Values& optimized_kf_poses,
      const std::vector<KeyframeRecord>& keyframes,
      const gtsam::Pose3& T_imu_eval_base);

 private:
  std::ofstream online_stream_;
};

}  // namespace rtk_slam
