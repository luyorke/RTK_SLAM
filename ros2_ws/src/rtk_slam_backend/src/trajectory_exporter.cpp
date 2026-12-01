#include "rtk_slam_backend/trajectory_exporter.hpp"

#include <gtsam/inference/Symbol.h>
#include <Eigen/Geometry>
#include <filesystem>
#include <iomanip>

namespace rtk_slam {

namespace fs = std::filesystem;

namespace {

void writeTumLine(std::ofstream& out, double stamp, const gtsam::Pose3& pose) {
  const Eigen::Vector3d t = pose.translation();
  const Eigen::Quaterniond q(pose.rotation().matrix());
  out << std::fixed << std::setprecision(9)
      << stamp << " "
      << t.x() << " " << t.y() << " " << t.z() << " "
      << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
}

}  // namespace

TrajectoryExporter::~TrajectoryExporter() {
  closeOnlineStream();
}

bool TrajectoryExporter::openOnlineStream(const std::string& output_dir) {
  if (output_dir.empty()) {
    return false;
  }
  std::error_code ec;
  fs::create_directories(output_dir, ec);
  if (ec) {
    return false;
  }
  online_stream_.open(fs::path(output_dir) / "traj_online.txt", std::ios::out | std::ios::trunc);
  return online_stream_.is_open();
}

void TrajectoryExporter::appendOnlinePose(
    double stamp,
    const gtsam::Pose3& T_map_imu,
    const gtsam::Pose3& T_imu_eval_base) {
  if (!online_stream_.is_open()) {
    return;
  }
  writeTumLine(online_stream_, stamp, T_map_imu.compose(T_imu_eval_base));
  online_stream_.flush();
}

void TrajectoryExporter::closeOnlineStream() {
  if (online_stream_.is_open()) {
    online_stream_.flush();
    online_stream_.close();
  }
}

bool TrajectoryExporter::writeEnuOriginJson(
    const std::string& output_dir,
    double lat0,
    double lon0,
    double alt0) {
  if (output_dir.empty()) {
    return false;
  }
  std::error_code ec;
  fs::create_directories(output_dir, ec);
  if (ec) {
    return false;
  }
  std::ofstream out(fs::path(output_dir) / "enu_origin.json", std::ios::out | std::ios::trunc);
  if (!out.is_open()) {
    return false;
  }
  out << std::fixed << std::setprecision(10)
      << "[\n"
      << "  " << lat0 << ",\n"
      << "  " << lon0 << ",\n"
      << "  " << alt0 << "\n"
      << "]\n";
  return out.good();
}

bool TrajectoryExporter::writeOfflineTrajectory(
    const std::string& output_dir,
    const std::vector<DenseOdomEntry>& dense_entries,
    const gtsam::Values& optimized_kf_poses,
    const std::vector<KeyframeRecord>& keyframes,
    const gtsam::Pose3& T_imu_eval_base) {
  if (output_dir.empty() || dense_entries.empty() || keyframes.empty()) {
    return false;
  }
  std::error_code ec;
  fs::create_directories(output_dir, ec);
  if (ec) {
    return false;
  }
  std::ofstream out(fs::path(output_dir) / "traj_offline.txt", std::ios::out | std::ios::trunc);
  if (!out.is_open()) {
    return false;
  }

  double last_stamp = -1e18;
  for (const auto& entry : dense_entries) {
    if (entry.stamp <= last_stamp) {
      continue;
    }
    const size_t kf_id = std::min(entry.parent_kf_id, keyframes.size() - 1);
    const gtsam::Symbol key('x', kf_id);
    if (!optimized_kf_poses.exists(key)) {
      continue;
    }
    const gtsam::Pose3 T_map_kf = optimized_kf_poses.at<gtsam::Pose3>(key);
    const gtsam::Pose3 T_rel = keyframes[kf_id].T_odom_imu.between(entry.T_odom_imu);
    gtsam::Pose3 map_imu = T_map_kf.compose(T_rel);
    const gtsam::Symbol next_key('x', kf_id + 1);
    if (kf_id + 1 < keyframes.size() && optimized_kf_poses.exists(next_key) &&
        entry.stamp > keyframes[kf_id].stamp && entry.stamp <= keyframes[kf_id + 1].stamp) {
      const auto& next = keyframes[kf_id + 1];
      const double alpha = (entry.stamp - keyframes[kf_id].stamp) / (next.stamp - keyframes[kf_id].stamp);
      const auto right = optimized_kf_poses.at<gtsam::Pose3>(next_key).compose(
          next.T_odom_imu.between(entry.T_odom_imu));
      map_imu = gtsam::Pose3(map_imu.rotation().slerp(alpha, right.rotation()),
                           (1.0 - alpha) * map_imu.translation() + alpha * right.translation());
    }
    writeTumLine(out, entry.stamp, map_imu.compose(T_imu_eval_base));
    last_stamp = entry.stamp;
  }
  return out.good();
}

}  // namespace rtk_slam
