#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "rtk_slam_backend/geo_converter.hpp"
#include "rtk_slam_backend/global_initializer.hpp"
#include "rtk_slam_backend/lio_interpolator.hpp"
#include "rtk_slam_backend/pose_graph_manager.hpp"
#include "rtk_slam_backend/recapture_manager.hpp"
#include "rtk_slam_backend/rtk_quality_gate.hpp"
#include "rtk_slam_backend/trajectory_exporter.hpp"

namespace rtk_slam {

namespace {

std::optional<gtsam::Pose3> odomMsgToPose3(const nav_msgs::msg::Odometry& msg) {
  const auto& p = msg.pose.pose.position;
  const auto& q = msg.pose.pose.orientation;
  const Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
  const gtsam::Point3 point(p.x, p.y, p.z);
  const double norm_sq = quat.squaredNorm();
  if (!point.allFinite() || !std::isfinite(norm_sq) || norm_sq < 1e-12) {
    return std::nullopt;
  }
  return gtsam::Pose3(gtsam::Rot3(quat.normalized()), point);
}

gtsam::Pose3 makePoseFromVecs(const std::vector<double>& t_vec, const std::vector<double>& r_vec) {
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  if (t_vec.size() == 3) {
    t << t_vec[0], t_vec[1], t_vec[2];
  }
  if (r_vec.size() == 9) {
    R << r_vec[0], r_vec[1], r_vec[2],
        r_vec[3], r_vec[4], r_vec[5],
        r_vec[6], r_vec[7], r_vec[8];
  }
  return gtsam::Pose3(gtsam::Rot3(R), gtsam::Point3(t));
}

}  // namespace

class RtkSlamBackendNode : public rclcpp::Node {
 public:
  RtkSlamBackendNode() : Node("rtk_slam_backend") {
    declareAndLoadParameters();

    gate_ = std::make_unique<RtkQualityGate>(gate_cfg_);
    initializer_ = std::make_unique<GlobalInitializer>(init_cfg_);
    recapture_ = std::make_unique<RecaptureManager>(recap_cfg_);
    pose_graph_ = std::make_unique<PoseGraphManager>(pg_cfg_);
    interpolator_ = std::make_unique<LioInterpolator>(4000);

    if (!output_dir_.empty()) {
      exporter_.openOnlineStream(output_dir_);
      decision_stream_.open(std::filesystem::path(output_dir_) / "rtk_decisions.csv");
      if (decision_stream_) {
        decision_stream_ << "stamp,corrected_stamp,decision,reason\n" << std::fixed << std::setprecision(9);
      } else {
        RCLCPP_ERROR(get_logger(), "Cannot open RTK decision log in %s", output_dir_.c_str());
      }
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    pub_global_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/rtk_slam/odom_global", 20);
    pub_map_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/rtk_slam/map_cloud", 2);
    background_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    map_timer_ = create_wall_timer(
        std::chrono::seconds(1), [this] { publishMap(); }, background_cb_group_);
    if (enable_loop_closure_) {
      loop_timer_ = create_wall_timer(
          std::chrono::milliseconds(50), [this] { detectLoopClosure(); }, background_cb_group_);
    }

    sub_lio_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        topic_lio_odom_, rclcpp::QoS(100),
        std::bind(&RtkSlamBackendNode::odomCallback, this, std::placeholders::_1));
    sub_lio_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        topic_lio_cloud_, rclcpp::SensorDataQoS().keep_last(50),
        std::bind(&RtkSlamBackendNode::cloudCallback, this, std::placeholders::_1));
    sub_gnss_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
        topic_gnss_fix_, rclcpp::SensorDataQoS().keep_last(100),
        std::bind(&RtkSlamBackendNode::gnssCallback, this, std::placeholders::_1));

    srv_export_ = this->create_service<std_srvs::srv::Trigger>(
        "/rtk_slam/export_trajectory",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          std::lock_guard<std::mutex> lock(mtx_);
          const bool ok = exportSnapshotLocked();
          res->success = ok;
          res->message = ok ? "Exported offline trajectory and enu_origin.json"
                            : "Export failed or backend not initialized";
        });

    RCLCPP_INFO(
        this->get_logger(),
        "rtk_slam_backend initialized (enable_rtk=%d, lever_arm=[%.3f,%.3f,%.3f], "
        "outlier_gate=%d, loop=%d, output_dir='%s')",
        static_cast<int>(enable_rtk_),
        lever_arm_imu_.x(), lever_arm_imu_.y(), lever_arm_imu_.z(),
        static_cast<int>(recap_cfg_.enable_outlier_gating),
        static_cast<int>(enable_loop_closure_),
        output_dir_.c_str());
  }

  ~RtkSlamBackendNode() override {
    std::lock_guard<std::mutex> lock(mtx_);
    for (const auto& meas : pending_rtk_) {
      recordDecision(meas.stamp, "skipped", "no_lio_at_shutdown");
    }
    for (const auto& sample : pre_init_fixes_) {
      recordDecision(sample.first.stamp, "skipped", "not_initialized");
    }
    for (const auto& candidate : recapture_requests_) {
      recordDecision(candidate.first, "skipped", "recapture_unconfirmed");
    }
    if (pose_graph_->isInitialized() && !output_dir_.empty() && !exportSnapshotLocked()) {
      RCLCPP_ERROR(get_logger(), "Final trajectory export failed in %s", output_dir_.c_str());
    }
    RCLCPP_INFO(
        this->get_logger(),
        "RTK-SLAM Summary: keyframes=%zu rtk_rx=%zu rtk_accepted=%zu rtk_rejected=%zu "
        "rtk_skipped=%zu recaptures=%zu loops=%zu",
        pose_graph_->keyframeCount(), stat_rtk_rx_, stat_rtk_accepted_,
        stat_rtk_rejected_, stat_rtk_skipped_, stat_recaptures_, stat_loops_);
  }

 private:
  bool exportSnapshotLocked() {
    if (output_dir_.empty() || !pose_graph_->isInitialized()) {
      return false;
    }
    const auto batch_vals = pose_graph_->optimizeOfflineBatch();
    const auto origin = geo_.originLla();
    return TrajectoryExporter::writeOfflineTrajectory(
        output_dir_, pose_graph_->denseOdomHistory(), batch_vals,
        pose_graph_->keyframes(), T_imu_eval_base_) &&
        TrajectoryExporter::writeEnuOriginJson(output_dir_, origin.x(), origin.y(), origin.z());
  }

  void declareAndLoadParameters() {
    topic_lio_odom_ = this->declare_parameter<std::string>("topics.lio_odom", "/lio/odom");
    topic_lio_cloud_ = this->declare_parameter<std::string>("topics.lio_cloud_body", "/lio/cloud_body");
    topic_gnss_fix_ = this->declare_parameter<std::string>("topics.gnss_fix", "/gnss/fix");

    map_frame_ = this->declare_parameter<std::string>("frames.map_frame", "map");
    odom_frame_ = this->declare_parameter<std::string>("frames.odom_frame", "odom");
    imu_frame_ = this->declare_parameter<std::string>("frames.imu_frame", "imu_link");

    enable_rtk_ = this->declare_parameter<bool>("backend.enable_rtk", true);
    const bool enable_lever_arm = this->declare_parameter<bool>("backend.enable_lever_arm", true);
    enable_loop_closure_ = this->declare_parameter<bool>("backend.enable_loop_closure", true);
    tf_slew_alpha_ = this->declare_parameter<double>("backend.tf_slew_alpha", 1.0);
    kf_min_dist_m_ = this->declare_parameter<double>("keyframe.min_dist_m", 0.5);
    kf_min_angle_rad_ =
        this->declare_parameter<double>("keyframe.min_angle_deg", 10.0) * M_PI / 180.0;
    output_dir_ = this->declare_parameter<std::string>("output.dir", "");

    const auto lever_vec =
        this->declare_parameter<std::vector<double>>("extrinsics.lever_arm_imu", {0.0, 0.0, 0.0});
    if (enable_lever_arm && lever_vec.size() == 3) {
      lever_arm_imu_ << lever_vec[0], lever_vec[1], lever_vec[2];
    } else {
      lever_arm_imu_.setZero();
    }
    const auto t_eval =
        this->declare_parameter<std::vector<double>>("extrinsics.t_imu_eval_base", {0.0, 0.0, 0.0});
    const auto r_eval = this->declare_parameter<std::vector<double>>(
        "extrinsics.r_imu_eval_base", {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
    T_imu_eval_base_ = makePoseFromVecs(t_eval, r_eval);

    // Quality Gate config
    const auto fix_st = this->declare_parameter<std::vector<int64_t>>("gate.fix_status_values", {2});
    const auto flt_st = this->declare_parameter<std::vector<int64_t>>("gate.float_status_values", {1, 0});
    gate_cfg_.fix_status_values.assign(fix_st.begin(), fix_st.end());
    gate_cfg_.float_status_values.assign(flt_st.begin(), flt_st.end());
    gate_cfg_.fix_sigma_xy_min = this->declare_parameter<double>("gate.fix_sigma_xy_min", 0.02);
    gate_cfg_.fix_sigma_z_min = this->declare_parameter<double>("gate.fix_sigma_z_min", 0.04);
    gate_cfg_.float_sigma_xy_min = this->declare_parameter<double>("gate.float_sigma_xy_min", 0.50);
    gate_cfg_.float_sigma_z_min = this->declare_parameter<double>("gate.float_sigma_z_min", 1.00);
    gate_cfg_.float_cov_scale = this->declare_parameter<double>("gate.float_cov_scale", 2.0);
    gate_cfg_.use_float = this->declare_parameter<bool>("backend.use_float", true);
    gate_cfg_.fix_cov_max_xy = this->declare_parameter<double>("gate.fix_cov_max_xy", 0.25);
    gate_cfg_.float_cov_max_xy = this->declare_parameter<double>("gate.float_cov_max_xy", 2.50);
    gate_cfg_.time_offset_gnss = this->declare_parameter<double>("extrinsics.time_offset_gnss", 0.0);

    // Initializer config
    init_cfg_.min_travel_m = this->declare_parameter<double>("init.min_travel_m", 3.0);
    init_cfg_.min_samples = static_cast<size_t>(this->declare_parameter<int>("init.min_samples", 10));
    init_cfg_.max_window_samples =
        static_cast<size_t>(this->declare_parameter<int>("init.max_window_samples", 80));
    init_cfg_.min_sample_spacing_m =
        this->declare_parameter<double>("init.min_sample_spacing_m", 0.10);
    init_cfg_.max_rmse_xy = this->declare_parameter<double>("init.max_rmse_xy", 0.15);
    init_cfg_.lever_arm_imu = lever_arm_imu_;

    // Recapture config
    recap_cfg_.enable_outlier_gating =
        this->declare_parameter<bool>("backend.enable_outlier_gating", true);
    recap_cfg_.jump_base_m = this->declare_parameter<double>("recapture.jump_base_m", 0.30);
    recap_cfg_.jump_rate_mps = this->declare_parameter<double>("recapture.jump_rate_mps", 0.05);
    recap_cfg_.chi2_thresh = this->declare_parameter<double>("recapture.chi2_thresh", 11.34);
    recap_cfg_.outage_timeout_s = this->declare_parameter<double>("recapture.outage_timeout_s", 5.0);
    recap_cfg_.confirm_count =
        static_cast<size_t>(this->declare_parameter<int>("recapture.confirm_count", 5));
    recap_cfg_.drift_ratio = this->declare_parameter<double>("recapture.drift_ratio", 0.05);
    recap_cfg_.drift_margin_m = this->declare_parameter<double>("recapture.drift_margin_m", 0.50);
    recap_cfg_.lever_arm_imu = lever_arm_imu_;

    // PoseGraph config
    pg_cfg_.odom_sigma_rot_rad = this->declare_parameter<double>("graph.odom_sigma_rot_rad", 0.01);
    pg_cfg_.odom_sigma_trans_m = this->declare_parameter<double>("graph.odom_sigma_trans_m", 0.02);
    pg_cfg_.attitude_sigma_rad =
        this->declare_parameter<double>("graph.attitude_sigma_deg", 0.8) * M_PI / 180.0;
    pg_cfg_.huber_k = this->declare_parameter<double>("graph.huber_k", 2.8);
    pg_cfg_.enable_attitude_factor =
        this->declare_parameter<bool>("backend.enable_attitude_factor", true);
    pg_cfg_.enable_robust_rtk_kernel =
        this->declare_parameter<bool>("backend.enable_robust_rtk_kernel", true);

    // Loop closure params
    loop_search_radius_ = this->declare_parameter<double>("loop.search_radius_m", 12.0);
    loop_min_time_diff_ = this->declare_parameter<double>("loop.min_time_diff_s", 30.0);
    loop_min_kf_gap_ = static_cast<size_t>(
        std::max<int64_t>(0, this->declare_parameter<int>("loop.min_kf_gap", 25)));
    loop_min_travel_m_ = this->declare_parameter<double>("loop.min_travel_dist_m", 20.0);
    loop_max_fitness_ = this->declare_parameter<double>("loop.max_fitness", 0.35);
    loop_voxel_leaf_ = this->declare_parameter<double>("loop.voxel_leaf_m", 0.3);
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr downsampleCloud(const sensor_msgs::msg::PointCloud2& msg) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr raw(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(msg, *raw);
    if (raw->empty()) {
      return nullptr;
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr ds(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::VoxelGrid<pcl::PointXYZI> vg;
    vg.setLeafSize(
        static_cast<float>(loop_voxel_leaf_),
        static_cast<float>(loop_voxel_leaf_),
        static_cast<float>(loop_voxel_leaf_));
    vg.setInputCloud(raw);
    vg.filter(*ds);
    return ds;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    if (msg->width == 0 || msg->height == 0) {
      return;
    }
    std::unique_lock<std::mutex> lock(mtx_);
    const auto ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    auto waiting = waiting_kf_clouds_.find(ns);
    if (waiting != waiting_kf_clouds_.end()) {
      const size_t id = waiting->second;
      lock.unlock();
      auto ds = downsampleCloud(*msg);
      lock.lock();
      if (!ds) {
        return;
      }
      waiting_kf_clouds_.erase(waiting);
      kf_clouds_[id] = ds;
      ++map_version_;
      if (pose_graph_->isInitialized() && enable_loop_closure_) {
        pending_loop_kf_ = std::max(id, pending_loop_kf_.value_or(id));
      }
    } else if (!has_last_odom_ || ns > last_odom_ns_) {
      pending_clouds_[ns] = msg;
      if (pending_clouds_.size() > 50) {
        pending_clouds_.erase(pending_clouds_.begin());
      }
    }
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    const auto pose = odomMsgToPose3(*msg);
    if (!pose) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring invalid LIO pose");
      return;
    }
    std::unique_lock<std::mutex> lock(mtx_);
    const rclcpp::Time ros_stamp(msg->header.stamp);
    if (has_last_odom_ && ros_stamp.nanoseconds() <= last_odom_ns_) {
      return;
    }
    last_odom_ns_ = ros_stamp.nanoseconds();
    const double stamp = ros_stamp.seconds();
    const gtsam::Pose3& T_odom_imu = *pose;

    if (has_last_odom_) {
      cumulative_lio_dist_ += (T_odom_imu.translation() - last_odom_pose_.translation()).norm();
    }
    last_odom_pose_ = T_odom_imu;
    has_last_odom_ = true;

    interpolator_->addPose(stamp, T_odom_imu);

    bool added_kf = false;
    size_t kf_id = 0;
    if (pose_graph_->keyframeCount() == 0) {
      kf_id = pose_graph_->addPreInitKeyframe(stamp, T_odom_imu);
      added_kf = true;
    } else {
      const auto& last_kf = pose_graph_->keyframes().back();
      const gtsam::Pose3 rel = last_kf.T_odom_imu.between(T_odom_imu);
      const double dist = rel.translation().norm();
      const double angle = gtsam::Rot3::Logmap(rel.rotation()).norm();
      if (dist >= kf_min_dist_m_ || angle >= kf_min_angle_rad_) {
        kf_id = pose_graph_->isInitialized()
                    ? pose_graph_->addKeyframe(stamp, T_odom_imu)
                    : pose_graph_->addPreInitKeyframe(stamp, T_odom_imu);
        added_kf = true;
      }
    }

    pose_graph_->recordDenseOdom(stamp, T_odom_imu);

    if (added_kf) {
      auto cloud = pending_clouds_.find(last_odom_ns_);
      pcl::PointCloud<pcl::PointXYZI>::Ptr ds;
      if (cloud != pending_clouds_.end()) {
        lock.unlock();
        ds = downsampleCloud(*cloud->second);
        lock.lock();
      }
      kf_clouds_.push_back(std::move(ds));
      last_factor_at_kf_.emplace_back();
      if (kf_clouds_.back()) {
        ++map_version_;
      } else {
        waiting_kf_clouds_[last_odom_ns_] = kf_id;
      }
      const size_t kf_count = pose_graph_->keyframeCount();
      for (auto it = waiting_kf_clouds_.begin(); it != waiting_kf_clouds_.end();) {
        if (it->second + 50 < kf_count) {
          it = waiting_kf_clouds_.erase(it);
        } else {
          ++it;
        }
      }
    }
    pending_clouds_.erase(pending_clouds_.begin(), pending_clouds_.upper_bound(last_odom_ns_));
    processPendingRtkLocked();
    if (added_kf && kf_clouds_[kf_id] && pose_graph_->isInitialized() && enable_loop_closure_) {
      pending_loop_kf_ = kf_id;
    }

    if (pose_graph_->isInitialized()) {
      publishGlobalOutputsLocked(msg->header.stamp, stamp, T_odom_imu);
    }
  }

  void gnssCallback(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    stat_rtk_rx_++;

    RawNavSatInput raw;
    raw.stamp = rclcpp::Time(msg->header.stamp).seconds();
    raw.status = msg->status.status;
    raw.latitude = msg->latitude;
    raw.longitude = msg->longitude;
    raw.altitude = msg->altitude;
    raw.covariance_type = msg->position_covariance_type;
    for (size_t i = 0; i < 9; ++i) {
      raw.position_covariance[i] = msg->position_covariance[i];
    }

    auto filtered = gate_->filter(raw, geo_);
    if (!filtered.has_value()) {
      recordDecision(raw.stamp + gate_cfg_.time_offset_gnss, "rejected", "quality_gate");
      return;
    }

    if (!geo_.isInitialized()) {
      if (filtered->tier != RtkTier::kFix) {
        recordDecision(filtered->stamp, "rejected", "origin_requires_fix");
        return;
      }
      geo_.setOrigin(filtered->lat, filtered->lon, filtered->alt);
      filtered->enu = geo_.forward(filtered->lat, filtered->lon, filtered->alt);
      if (!output_dir_.empty()) {
        TrajectoryExporter::writeEnuOriginJson(output_dir_, filtered->lat, filtered->lon, filtered->alt);
      }
      RCLCPP_INFO(
          this->get_logger(),
          "ENU origin set from first RTK Fix: lat=%.8f lon=%.8f alt=%.3f",
          filtered->lat, filtered->lon, filtered->alt);
    }

    pending_rtk_.push_back(*filtered);
    while (pending_rtk_.size() > 200) {
      recordDecision(pending_rtk_.front().stamp, "skipped", "lio_queue_overflow");
      pending_rtk_.pop_front();
    }

    processPendingRtkLocked();
  }

  size_t findNearestKeyframeLocked(double stamp) const {
    const auto& kfs = pose_graph_->keyframes();
    if (kfs.empty()) {
      return 0;
    }
    auto it = std::lower_bound(
        kfs.begin(), kfs.end(), stamp,
        [](const KeyframeRecord& kf, double t) { return kf.stamp < t; });
    if (it == kfs.end()) {
      return kfs.back().id;
    }
    if (it == kfs.begin()) {
      return kfs.front().id;
    }
    const auto prev = std::prev(it);
    return (std::fabs(it->stamp - stamp) < std::fabs(prev->stamp - stamp)) ? it->id : prev->id;
  }

  void recordDecision(double stamp, std::string_view decision, const char* reason) {
    if (decision == "accepted") {
      ++stat_rtk_accepted_;
    } else if (decision == "rejected") {
      ++stat_rtk_rejected_;
    } else {
      ++stat_rtk_skipped_;
    }
    if (decision_stream_.is_open()) {
      decision_stream_ << stamp - gate_cfg_.time_offset_gnss << ',' << stamp << ','
                       << decision << ',' << reason << '\n';
      decision_stream_.flush();
    }
  }

  RtkFactorRequest factorFor(const RtkMeasurement& meas, const gtsam::Pose3& T_odom_rtk) const {
    const size_t id = findNearestKeyframeLocked(meas.stamp);
    const auto& T_odom_kf = pose_graph_->keyframes()[id].T_odom_imu;
    // The stored keyframe pose stays valid throughout a stop, even after it
    // leaves the interpolation buffer. Only the GNSS-time pose needs interpolation.
    const auto antenna_at_kf = T_odom_kf.between(T_odom_rtk).transformFrom(lever_arm_imu_);
    return {id, meas.enu, antenna_at_kf, meas.sigma};
  }

  bool useFactor(double stamp, const RtkFactorRequest& req, bool force = false) {
    auto& previous = last_factor_at_kf_[req.kf_id];
    if (!force && previous &&
        (previous->lever_arm_eff - req.lever_arm_eff).norm() <= gate_cfg_.fix_sigma_xy_min &&
        (previous->sigma.array() <= req.sigma.array()).all()) {
      recordDecision(stamp, "skipped", "redundant_stationary");
      return false;
    }
    previous = req;
    return true;
  }

  void processPendingRtkLocked() {
    if (pose_graph_->keyframeCount() == 0 || pending_rtk_.empty()) {
      return;
    }

    while (!pending_rtk_.empty()) {
      const auto& meas = pending_rtk_.front();
      const auto T_odom_rtk = interpolator_->query(meas.stamp, 0.30);
      if (!T_odom_rtk.has_value()) {
        // Once odometry has passed this stamp, an interpolation gap cannot be repaired.
        if (meas.stamp <= pose_graph_->denseOdomHistory().back().stamp) {
          recordDecision(meas.stamp, "skipped", "no_lio_bracket");
          pending_rtk_.pop_front();
          continue;
        }
        break;
      }

      if (!pose_graph_->isInitialized()) {
        if (meas.tier == RtkTier::kFix) {
          if (!initializer_->addSample(*T_odom_rtk, meas.enu)) {
            recordDecision(meas.stamp, "skipped", "init_spatially_redundant");
            pending_rtk_.pop_front();
            continue;
          }
          pre_init_fixes_.emplace_back(meas, *T_odom_rtk);
          if (pre_init_fixes_.size() > init_cfg_.max_window_samples) {
            recordDecision(pre_init_fixes_.front().first.stamp, "skipped", "outside_init_window");
            pre_init_fixes_.pop_front();
          }
          std::vector<size_t> inliers;
          auto init_T = initializer_->tryInitialize(&inliers);
          if (init_T.has_value()) {
            pose_graph_->initializeGraph(*init_T);
            ++map_version_;
            smoothed_T_map_odom_ = pose_graph_->latestMapToOdom();
            has_smoothed_tf_ = true;
            RCLCPP_INFO(
                this->get_logger(),
                "4-DoF global init succeeded after %.2f m travel (%zu keyframes backfilled)",
                initializer_->travelDistance(), pose_graph_->keyframeCount());

            auto inlier = inliers.begin();
            for (size_t i = 0; i < pre_init_fixes_.size(); ++i) {
              const auto& [fix, pose] = pre_init_fixes_[i];
              if (inlier == inliers.end() || *inlier != i) {
                recordDecision(fix.stamp, "rejected", "init_outlier");
                continue;
              }
              ++inlier;
              if (!enable_rtk_) {
                recordDecision(fix.stamp, "skipped", "rtk_disabled");
                continue;
              }
              const auto req = factorFor(fix, pose);
              if (useFactor(fix.stamp, req)) {
                pose_graph_->addRtkFactor(req);
                ++map_version_;
                recordDecision(fix.stamp, "accepted", "initialization");
              }
            }
            if (enable_rtk_) {
              const auto& [fix, pose] = pre_init_fixes_[inliers.back()];
              recapture_->seedAccepted(fix, pose, cumulative_lio_dist_);
            }
            pre_init_fixes_.clear();
          }
        } else {
          recordDecision(meas.stamp, "skipped", "init_requires_fix");
        }
        pending_rtk_.pop_front();
        continue;
      }

      if (!enable_rtk_) {
        recordDecision(meas.stamp, "skipped", "rtk_disabled");
        pending_rtk_.pop_front();
        continue;
      }

      const auto req = factorFor(meas, *T_odom_rtk);
      const gtsam::Pose3 T_map_odom = pose_graph_->latestMapToOdom();
      const gtsam::Pose3 est_T_map_imu = T_map_odom.compose(*T_odom_rtk);
      const auto adj = T_odom_rtk->between(pose_graph_->keyframes()[req.kf_id].T_odom_imu).AdjointMap();
      const gtsam::Matrix6 cov = adj * pose_graph_->marginalCovariance(req.kf_id) * adj.transpose();
      const auto decision = recapture_->evaluate(
          meas, T_map_odom, *T_odom_rtk, est_T_map_imu, cov, cumulative_lio_dist_);

      if (decision.decision == GateDecision::kAcceptNormal) {
        if (useFactor(meas.stamp, req)) {
          pose_graph_->addRtkFactor(req);
          ++map_version_;
          recordDecision(meas.stamp, "accepted", "tracking");
        }
      } else if (decision.decision == GateDecision::kAcceptRecapture) {
        recapture_requests_.emplace(meas.stamp, req);
        std::vector<RtkFactorRequest> batch;
        std::vector<double> inserted;
        for (const auto& confirmed : decision.confirmed_batch) {
          const auto& candidate = recapture_requests_.at(confirmed.stamp);
          if (useFactor(confirmed.stamp, candidate, batch.empty())) {
            batch.push_back(candidate);
            inserted.push_back(confirmed.stamp);
          }
          recapture_requests_.erase(confirmed.stamp);
        }
        pose_graph_->addRtkRecaptureBatch(batch);
        ++map_version_;
        for (double stamp : inserted) {
          recordDecision(stamp, "accepted", "recapture");
        }
        stat_recaptures_++;
        RCLCPP_INFO(get_logger(), "Post-outage RTK recapture accepted (%zu factors)", batch.size());
      } else {
        recapture_requests_.emplace(meas.stamp, req);
      }
      if (!recapture_requests_.empty()) {
        const auto pending = recapture_->pendingStamps();
        for (auto it = recapture_requests_.begin(); it != recapture_requests_.end();) {
          if (std::find(pending.begin(), pending.end(), it->first) == pending.end()) {
            if (it->first == meas.stamp) {
              recordDecision(it->first, "rejected", "outlier_gate");
            } else {
              recordDecision(it->first, "skipped", "recapture_unconfirmed");
            }
            it = recapture_requests_.erase(it);
          } else {
            ++it;
          }
        }
      }

      pending_rtk_.pop_front();
    }
  }

  void publishMap() {
    const size_t sub_count = pub_map_cloud_->get_subscription_count();
    if (sub_count == 0) {
      return;
    }
    std::vector<std::pair<gtsam::Pose3, pcl::PointCloud<pcl::PointXYZI>::ConstPtr>> snapshot;
    int64_t stamp_ns = 0;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (!pose_graph_->isInitialized() ||
          (map_version_ == last_published_map_version_ && sub_count <= last_map_sub_count_)) {
        last_map_sub_count_ = sub_count;
        return;
      }
      last_published_map_version_ = map_version_;
      last_map_sub_count_ = sub_count;
      stamp_ns = last_odom_ns_;
      snapshot.reserve(kf_clouds_.size());
      for (size_t id = 0; id < kf_clouds_.size(); ++id) {
        if (kf_clouds_[id]) {
          snapshot.emplace_back(pose_graph_->keyframeEstimate(id), kf_clouds_[id]);
        }
      }
    }
    if (snapshot.empty()) {
      return;
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr assembled(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::PointCloud<pcl::PointXYZI> transformed;
    for (const auto& [pose, cloud] : snapshot) {
      pcl::transformPointCloud(*cloud, transformed, pose.matrix().cast<float>());
      *assembled += transformed;
    }
    if (assembled->empty()) {
      return;
    }
    pcl::PointCloud<pcl::PointXYZI> downsampled;
    pcl::VoxelGrid<pcl::PointXYZI> vg;
    const float leaf = static_cast<float>(std::max(0.1, loop_voxel_leaf_));
    vg.setLeafSize(leaf, leaf, leaf);
    vg.setInputCloud(assembled);
    vg.filter(downsampled);
    const auto& out_cloud = downsampled.empty() ? *assembled : downsampled;
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(out_cloud, msg);
    msg.header.frame_id = map_frame_;
    msg.header.stamp = rclcpp::Time(stamp_ns);
    pub_map_cloud_->publish(msg);
  }

  void detectLoopClosure() {
    std::unique_lock<std::mutex> lock(mtx_);
    if (!pending_loop_kf_) {
      return;
    }
    const size_t cur_kf = *std::exchange(pending_loop_kf_, std::nullopt);
    if (stat_loops_ > 0 && cur_kf < last_loop_kf_ + 10) {
      return;
    }
    if (cur_kf >= kf_clouds_.size() || !kf_clouds_[cur_kf] || kf_clouds_[cur_kf]->size() < 50) {
      return;
    }
    const gtsam::Pose3 cur_pose = pose_graph_->keyframeEstimate(cur_kf);

    int best_cand = -1;
    double best_dist = loop_search_radius_;
    for (size_t i = 0; i < cur_kf; ++i) {
      if (!pose_graph_->hasLoopSeparation(i, cur_kf, loop_min_time_diff_,
                                          loop_min_kf_gap_, loop_min_travel_m_)) {
        continue;
      }
      if (i >= kf_clouds_.size() || !kf_clouds_[i]) {
        continue;
      }
      const double d =
          (pose_graph_->keyframeEstimate(i).translation() - cur_pose.translation()).norm();
      if (d < best_dist) {
        best_dist = d;
        best_cand = static_cast<int>(i);
      }
    }
    if (best_cand < 0) {
      return;
    }

    const gtsam::Pose3 cand_pose = pose_graph_->keyframeEstimate(static_cast<size_t>(best_cand));
    const pcl::PointCloud<pcl::PointXYZI>::ConstPtr source = kf_clouds_[cur_kf];
    std::vector<std::pair<gtsam::Pose3, pcl::PointCloud<pcl::PointXYZI>::ConstPtr>> submap;
    const int start_i = std::max(0, best_cand - 4);
    const int end_i = std::min(static_cast<int>(cur_kf) - 1, best_cand + 4);
    for (int j = start_i; j <= end_i; ++j) {
      if (j >= static_cast<int>(kf_clouds_.size()) || !kf_clouds_[j]) {
        continue;
      }
      submap.emplace_back(cand_pose.between(pose_graph_->keyframeEstimate(j)), kf_clouds_[j]);
    }
    lock.unlock();
    pcl::PointCloud<pcl::PointXYZI>::Ptr target_submap(new pcl::PointCloud<pcl::PointXYZI>());
    for (const auto& [T_cand_j, cloud] : submap) {
      pcl::PointCloud<pcl::PointXYZI> transformed;
      pcl::transformPointCloud(*cloud, transformed, T_cand_j.matrix().cast<float>());
      *target_submap += transformed;
    }
    if (target_submap->size() < 100) {
      return;
    }

    const gtsam::Pose3 init_guess = cand_pose.between(cur_pose);
    pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> gicp;
    gicp.setMaxCorrespondenceDistance(1.5);
    gicp.setMaximumIterations(30);
    gicp.setTransformationEpsilon(1e-4);
    gicp.setInputSource(source);
    gicp.setInputTarget(target_submap);

    pcl::PointCloud<pcl::PointXYZI> aligned;
    gicp.align(aligned, init_guess.matrix().cast<float>());
    if (!gicp.hasConverged()) {
      return;
    }
    const double fitness = gicp.getFitnessScore();
    if (!std::isfinite(fitness) || fitness > loop_max_fitness_) {
      return;
    }

    const Eigen::Matrix4d T_cand_cur_mat = gicp.getFinalTransformation().cast<double>();
    const gtsam::Pose3 T_cand_cur(
        gtsam::Rot3(T_cand_cur_mat.block<3, 3>(0, 0)),
        gtsam::Point3(T_cand_cur_mat.block<3, 1>(0, 3)));

    // Reject geometrically implausible GICP snaps (e.g., adjacent parallel corridor walls)
    lock.lock();
    const auto current_relative = pose_graph_->keyframeEstimate(static_cast<size_t>(best_cand))
                                      .between(pose_graph_->keyframeEstimate(cur_kf));
    const gtsam::Pose3 delta = current_relative.between(T_cand_cur);
    const double delta_trans = delta.translation().norm();
    const double delta_rot_deg = gtsam::Rot3::Logmap(delta.rotation()).norm() * 180.0 / M_PI;
    if (delta_trans > 3.0 || delta_rot_deg > 15.0) {
      return;
    }

    Eigen::Matrix<double, 6, 1> sigmas;
    const double s_trans = std::max(0.08, std::sqrt(fitness));
    const double s_rot = std::max(0.02, 0.2 * s_trans);
    sigmas << s_rot, s_rot, s_rot, s_trans, s_trans, s_trans;
    pose_graph_->addLoopFactor(static_cast<size_t>(best_cand), cur_kf, T_cand_cur, sigmas);
    ++map_version_;
    last_loop_kf_ = cur_kf;
    stat_loops_++;
    RCLCPP_INFO(
        this->get_logger(),
        "Loop closure added: kf %d <-> kf %zu (fitness=%.4f, dT=%.2fm, dR=%.1fdeg)",
        best_cand, cur_kf, fitness, delta_trans, delta_rot_deg);
  }

  void publishGlobalOutputsLocked(
      const builtin_interfaces::msg::Time& ros_stamp,
      double stamp_sec,
      const gtsam::Pose3& T_odom_imu) {
    const gtsam::Pose3 target_T_map_odom = pose_graph_->latestMapToOdom();
    if (!has_smoothed_tf_ || tf_slew_alpha_ >= 0.999) {
      smoothed_T_map_odom_ = target_T_map_odom;
      has_smoothed_tf_ = true;
    } else {
      smoothed_T_map_odom_ = smoothed_T_map_odom_.interpolateRt(target_T_map_odom, tf_slew_alpha_);
    }

    // Broadcast TF map -> odom
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = ros_stamp;
    tf_msg.header.frame_id = map_frame_;
    tf_msg.child_frame_id = odom_frame_;
    const Eigen::Vector3d t_mo = smoothed_T_map_odom_.translation();
    const Eigen::Quaterniond q_mo(smoothed_T_map_odom_.rotation().matrix());
    tf_msg.transform.translation.x = t_mo.x();
    tf_msg.transform.translation.y = t_mo.y();
    tf_msg.transform.translation.z = t_mo.z();
    tf_msg.transform.rotation.x = q_mo.x();
    tf_msg.transform.rotation.y = q_mo.y();
    tf_msg.transform.rotation.z = q_mo.z();
    tf_msg.transform.rotation.w = q_mo.w();
    tf_broadcaster_->sendTransform(tf_msg);

    // Publish global odometry in map frame & log causal online trajectory
    // Use smoothed_T_map_odom_ so TF map->odom, /rtk_slam/odom_global, and traj_online.txt stay consistent.
    const gtsam::Pose3 T_map_imu = smoothed_T_map_odom_.compose(T_odom_imu);
    nav_msgs::msg::Odometry global_odom;
    global_odom.header.stamp = ros_stamp;
    global_odom.header.frame_id = map_frame_;
    global_odom.child_frame_id = imu_frame_;
    const Eigen::Vector3d t_mi = T_map_imu.translation();
    const Eigen::Quaterniond q_mi(T_map_imu.rotation().matrix());
    global_odom.pose.pose.position.x = t_mi.x();
    global_odom.pose.pose.position.y = t_mi.y();
    global_odom.pose.pose.position.z = t_mi.z();
    global_odom.pose.pose.orientation.x = q_mi.x();
    global_odom.pose.pose.orientation.y = q_mi.y();
    global_odom.pose.pose.orientation.z = q_mi.z();
    global_odom.pose.pose.orientation.w = q_mi.w();
    pub_global_odom_->publish(global_odom);

    exporter_.appendOnlinePose(stamp_sec, T_map_imu, T_imu_eval_base_);
  }

  std::mutex mtx_;

  // Parameters
  std::string topic_lio_odom_, topic_lio_cloud_, topic_gnss_fix_;
  std::string map_frame_, odom_frame_, imu_frame_, output_dir_;
  bool enable_rtk_ = true;
  bool enable_loop_closure_ = true;
  double tf_slew_alpha_ = 1.0;
  double kf_min_dist_m_ = 0.5;
  double kf_min_angle_rad_ = 10.0 * M_PI / 180.0;
  double loop_search_radius_ = 12.0;
  double loop_min_time_diff_ = 30.0;
  size_t loop_min_kf_gap_ = 25;
  double loop_min_travel_m_ = 20.0;
  double loop_max_fitness_ = 0.35;
  double loop_voxel_leaf_ = 0.3;

  Eigen::Vector3d lever_arm_imu_ = Eigen::Vector3d::Zero();
  gtsam::Pose3 T_imu_eval_base_ = gtsam::Pose3::Identity();

  RtkGateConfig gate_cfg_;
  InitConfig init_cfg_;
  RecaptureConfig recap_cfg_;
  PoseGraphConfig pg_cfg_;

  // Core modules
  GeoConverter geo_;
  std::unique_ptr<RtkQualityGate> gate_;
  std::unique_ptr<GlobalInitializer> initializer_;
  std::unique_ptr<RecaptureManager> recapture_;
  std::unique_ptr<PoseGraphManager> pose_graph_;
  std::unique_ptr<LioInterpolator> interpolator_;
  TrajectoryExporter exporter_;

  // Runtime buffers & state
  bool has_last_odom_ = false;
  gtsam::Pose3 last_odom_pose_ = gtsam::Pose3::Identity();
  double cumulative_lio_dist_ = 0.0;
  bool has_smoothed_tf_ = false;
  gtsam::Pose3 smoothed_T_map_odom_ = gtsam::Pose3::Identity();
  std::ofstream decision_stream_;

  std::deque<RtkMeasurement> pending_rtk_;
  std::deque<std::pair<RtkMeasurement, gtsam::Pose3>> pre_init_fixes_;
  std::map<double, RtkFactorRequest> recapture_requests_;
  std::vector<std::optional<RtkFactorRequest>> last_factor_at_kf_;
  int64_t last_odom_ns_ = 0;
  std::map<int64_t, size_t> waiting_kf_clouds_;
  std::map<int64_t, sensor_msgs::msg::PointCloud2::ConstSharedPtr> pending_clouds_;
  std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> kf_clouds_;
  std::optional<size_t> pending_loop_kf_;

  // Stats
  size_t stat_rtk_rx_ = 0;
  size_t stat_rtk_accepted_ = 0;
  size_t stat_rtk_rejected_ = 0;
  size_t stat_rtk_skipped_ = 0;
  size_t stat_recaptures_ = 0;
  size_t stat_loops_ = 0;
  size_t last_loop_kf_ = 0;
  uint64_t map_version_ = 0;
  uint64_t last_published_map_version_ = 0;
  size_t last_map_sub_count_ = 0;

  // ROS interfaces
  rclcpp::CallbackGroup::SharedPtr background_cb_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_lio_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lio_cloud_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_gnss_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_global_odom_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_cloud_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::TimerBase::SharedPtr loop_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_export_;
};

}  // namespace rtk_slam

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rtk_slam::RtkSlamBackendNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  exec.spin();
  exec.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
