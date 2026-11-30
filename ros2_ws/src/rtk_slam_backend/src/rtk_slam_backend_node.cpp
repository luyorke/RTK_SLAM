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
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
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

gtsam::Pose3 odomMsgToPose3(const nav_msgs::msg::Odometry& msg) {
  const auto& p = msg.pose.pose.position;
  const auto& q = msg.pose.pose.orientation;
  const Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
  return gtsam::Pose3(gtsam::Rot3(quat.normalized()), gtsam::Point3(p.x, p.y, p.z));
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
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    pub_global_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/rtk_slam/odom_global", 20);
    pub_map_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/rtk_slam/map_cloud", 2);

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
          const bool ok = finalizeAndExport();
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
    finalizeAndExport();
  }

  bool finalizeAndExport() {
    std::lock_guard<std::mutex> lock(mtx_);
    if (exported_ || !pose_graph_->isInitialized()) {
      return exported_;
    }
    if (!output_dir_.empty()) {
      const auto batch_vals = pose_graph_->optimizeOfflineBatch();
      const bool ok_traj = TrajectoryExporter::writeOfflineTrajectory(
          output_dir_, pose_graph_->denseOdomHistory(), batch_vals,
          pose_graph_->keyframes(), T_imu_eval_base_);
      const auto origin = geo_.originLla();
      const bool ok_orig = TrajectoryExporter::writeEnuOriginJson(
          output_dir_, origin.x(), origin.y(), origin.z());
      exporter_.closeOnlineStream();
      exported_ = ok_traj && ok_orig;
    }
    RCLCPP_INFO(
        this->get_logger(),
        "RTK-SLAM Summary: keyframes=%zu rtk_rx=%zu rtk_accepted=%zu rtk_rejected=%zu "
        "recaptures=%zu loops=%zu",
        pose_graph_->keyframeCount(), stat_rtk_rx_, stat_rtk_accepted_,
        stat_rtk_rejected_, stat_recaptures_, stat_loops_);
    return exported_;
  }

 private:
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
    loop_max_fitness_ = this->declare_parameter<double>("loop.max_fitness", 0.35);
    loop_voxel_leaf_ = this->declare_parameter<double>("loop.voxel_leaf_m", 0.3);
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr raw(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(*msg, *raw);
    if (raw->empty()) {
      return;
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr ds(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::VoxelGrid<pcl::PointXYZI> vg;
    vg.setLeafSize(
        static_cast<float>(loop_voxel_leaf_),
        static_cast<float>(loop_voxel_leaf_),
        static_cast<float>(loop_voxel_leaf_));
    vg.setInputCloud(raw);
    vg.filter(*ds);

    std::lock_guard<std::mutex> lock(mtx_);
    latest_cloud_stamp_ = rclcpp::Time(msg->header.stamp).seconds();
    latest_cloud_ = ds;
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    const gtsam::Pose3 T_odom_imu = odomMsgToPose3(*msg);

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
      // Attach latest body cloud if close in time
      if (latest_cloud_ && std::fabs(latest_cloud_stamp_ - stamp) < 0.15) {
        kf_clouds_.push_back(latest_cloud_);
      } else {
        kf_clouds_.push_back(nullptr);
      }

      processPendingRtkLocked();

      if (pose_graph_->isInitialized() && enable_loop_closure_) {
        tryDetectLoopClosureLocked(kf_id);
      }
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
    for (size_t i = 0; i < 9; ++i) {
      raw.position_covariance[i] = msg->position_covariance[i];
    }

    auto filtered = gate_->filter(raw, geo_);
    if (!filtered.has_value()) {
      stat_rtk_rejected_++;
      return;
    }

    if (!geo_.isInitialized()) {
      if (filtered->tier != RtkTier::kFix) {
        stat_rtk_rejected_++;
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

  void processPendingRtkLocked() {
    if (pose_graph_->keyframeCount() == 0 || pending_rtk_.empty()) {
      return;
    }

    while (!pending_rtk_.empty()) {
      const auto& meas = pending_rtk_.front();
      const auto T_odom_rtk = interpolator_->query(meas.stamp, 0.30);
      if (!T_odom_rtk.has_value()) {
        // Wait if RTK timestamp is slightly ahead of newest LIO message; drop if way too old
        if (has_last_odom_ && !pose_graph_->denseOdomHistory().empty() &&
            meas.stamp < pose_graph_->denseOdomHistory().back().stamp - 1.0) {
          pending_rtk_.pop_front();
          continue;
        }
        break;
      }

      if (!pose_graph_->isInitialized()) {
        if (meas.tier == RtkTier::kFix) {
          initializer_->addSample(*T_odom_rtk, meas.enu);
          pre_init_fixes_.push_back(meas);
          auto init_T = initializer_->tryInitialize();
          if (init_T.has_value()) {
            pose_graph_->initializeGraph(*init_T);
            smoothed_T_map_odom_ = pose_graph_->latestMapToOdom();
            has_smoothed_tf_ = true;
            RCLCPP_INFO(
                this->get_logger(),
                "4-DoF global init succeeded after %.2f m travel (%zu keyframes backfilled)",
                initializer_->travelDistance(), pose_graph_->keyframeCount());

            if (enable_rtk_) {
              for (const auto& fix : pre_init_fixes_) {
                const size_t kf_id = findNearestKeyframeLocked(fix.stamp);
                const auto l_eff = interpolator_->computeEffectiveLeverArm(
                    pose_graph_->keyframes()[kf_id].stamp, fix.stamp, lever_arm_imu_, 0.6, 0.3);
                if (l_eff.has_value()) {
                  pose_graph_->addRtkFactor(
                      RtkFactorRequest{kf_id, fix.enu, *l_eff, fix.sigma});
                  stat_rtk_accepted_++;
                }
              }
              recapture_->seedAccepted(meas, *T_odom_rtk, cumulative_lio_dist_);
            }
            pre_init_fixes_.clear();
          }
        }
        pending_rtk_.pop_front();
        continue;
      }

      if (!enable_rtk_) {
        pending_rtk_.pop_front();
        continue;
      }

      const size_t kf_id = findNearestKeyframeLocked(meas.stamp);
      const double kf_stamp = pose_graph_->keyframes()[kf_id].stamp;
      const auto l_eff =
          interpolator_->computeEffectiveLeverArm(kf_stamp, meas.stamp, lever_arm_imu_, 0.6, 0.3);
      if (!l_eff.has_value()) {
        pending_rtk_.pop_front();
        continue;
      }

      const gtsam::Pose3 T_map_odom = pose_graph_->latestMapToOdom();
      const gtsam::Pose3 est_T_map_imu = T_map_odom.compose(*T_odom_rtk);
      const auto cov = pose_graph_->marginalCovariance(kf_id);
      const auto decision = recapture_->evaluate(
          meas, T_map_odom, *T_odom_rtk, est_T_map_imu, cov, cumulative_lio_dist_);

      if (decision.decision == GateDecision::kAcceptNormal) {
        pose_graph_->addRtkFactor(RtkFactorRequest{kf_id, meas.enu, *l_eff, meas.sigma});
        stat_rtk_accepted_++;
      } else if (decision.decision == GateDecision::kAcceptRecapture) {
        std::vector<RtkFactorRequest> batch;
        for (const auto& confirmed_m : decision.confirmed_batch) {
          const size_t c_kf = findNearestKeyframeLocked(confirmed_m.stamp);
          const auto c_leff = interpolator_->computeEffectiveLeverArm(
              pose_graph_->keyframes()[c_kf].stamp, confirmed_m.stamp, lever_arm_imu_, 0.6, 0.3);
          if (c_leff.has_value()) {
            batch.push_back(RtkFactorRequest{c_kf, confirmed_m.enu, *c_leff, confirmed_m.sigma});
          }
        }
        if (!batch.empty()) {
          pose_graph_->addRtkRecaptureBatch(batch);
          stat_rtk_accepted_ += batch.size();
          stat_recaptures_++;
          RCLCPP_INFO(
              this->get_logger(),
              "Post-outage RTK recapture accepted (%zu confirmed Fixes)", batch.size());
        }
      } else {
        stat_rtk_rejected_++;
      }

      pending_rtk_.pop_front();
    }
  }

  void tryDetectLoopClosureLocked(size_t cur_kf) {
    if (stat_loops_ > 0 && cur_kf < last_loop_kf_ + 10) {
      return;
    }
    if (cur_kf >= kf_clouds_.size() || !kf_clouds_[cur_kf] || kf_clouds_[cur_kf]->size() < 50) {
      return;
    }
    const double cur_stamp = pose_graph_->keyframes()[cur_kf].stamp;
    const gtsam::Pose3 cur_pose = pose_graph_->keyframeEstimate(cur_kf);

    int best_cand = -1;
    double best_dist = loop_search_radius_;
    for (size_t i = 0; i < cur_kf; ++i) {
      if (cur_stamp - pose_graph_->keyframes()[i].stamp < loop_min_time_diff_) {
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

    // Build local submap around best_cand in candidate's local frame
    const gtsam::Pose3 cand_pose = pose_graph_->keyframeEstimate(static_cast<size_t>(best_cand));
    pcl::PointCloud<pcl::PointXYZI>::Ptr target_submap(new pcl::PointCloud<pcl::PointXYZI>());
    const int start_i = std::max(0, best_cand - 4);
    const int end_i = std::min(static_cast<int>(cur_kf) - 1, best_cand + 4);
    for (int j = start_i; j <= end_i; ++j) {
      if (j >= static_cast<int>(kf_clouds_.size()) || !kf_clouds_[j]) {
        continue;
      }
      const gtsam::Pose3 T_cand_j = cand_pose.between(pose_graph_->keyframeEstimate(j));
      pcl::PointCloud<pcl::PointXYZI> transformed;
      pcl::transformPointCloud(*kf_clouds_[j], transformed, T_cand_j.matrix().cast<float>());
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
    gicp.setInputSource(kf_clouds_[cur_kf]);
    gicp.setInputTarget(target_submap);

    pcl::PointCloud<pcl::PointXYZI> aligned;
    gicp.align(aligned, init_guess.matrix().cast<float>());
    if (!gicp.hasConverged() || gicp.getFitnessScore() > loop_max_fitness_) {
      return;
    }

    const Eigen::Matrix4d T_cand_cur_mat = gicp.getFinalTransformation().cast<double>();
    const gtsam::Pose3 T_cand_cur(
        gtsam::Rot3(T_cand_cur_mat.block<3, 3>(0, 0)),
        gtsam::Point3(T_cand_cur_mat.block<3, 1>(0, 3)));

    // Reject geometrically implausible GICP snaps (e.g., adjacent parallel corridor walls)
    const gtsam::Pose3 delta = init_guess.between(T_cand_cur);
    const double delta_trans = delta.translation().norm();
    const double delta_rot_deg = gtsam::Rot3::Logmap(delta.rotation()).norm() * 180.0 / M_PI;
    if (delta_trans > 3.0 || delta_rot_deg > 15.0) {
      return;
    }

    Eigen::Matrix<double, 6, 1> sigmas;
    const double s_trans = std::max(0.08, std::sqrt(gicp.getFitnessScore()));
    const double s_rot = std::max(0.02, 0.2 * s_trans);
    sigmas << s_rot, s_rot, s_rot, s_trans, s_trans, s_trans;
    pose_graph_->addLoopFactor(static_cast<size_t>(best_cand), cur_kf, T_cand_cur, sigmas);
    last_loop_kf_ = cur_kf;
    stat_loops_++;
    RCLCPP_INFO(
        this->get_logger(),
        "Loop closure added: kf %d <-> kf %zu (fitness=%.4f, dT=%.2fm, dR=%.1fdeg)",
        best_cand, cur_kf, gicp.getFitnessScore(), delta_trans, delta_rot_deg);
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
    const gtsam::Pose3 T_map_imu = target_T_map_odom.compose(T_odom_imu);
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
  bool exported_ = false;

  std::deque<RtkMeasurement> pending_rtk_;
  std::vector<RtkMeasurement> pre_init_fixes_;
  double latest_cloud_stamp_ = 0.0;
  pcl::PointCloud<pcl::PointXYZI>::Ptr latest_cloud_;
  std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> kf_clouds_;

  // Stats
  size_t stat_rtk_rx_ = 0;
  size_t stat_rtk_accepted_ = 0;
  size_t stat_rtk_rejected_ = 0;
  size_t stat_recaptures_ = 0;
  size_t stat_loops_ = 0;
  size_t last_loop_kf_ = 0;

  // ROS interfaces
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_lio_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lio_cloud_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_gnss_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_global_odom_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_cloud_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_export_;
};

}  // namespace rtk_slam

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rtk_slam::RtkSlamBackendNode>();
  rclcpp::spin(node);
  node->finalizeAndExport();
  rclcpp::shutdown();
  return 0;
}
