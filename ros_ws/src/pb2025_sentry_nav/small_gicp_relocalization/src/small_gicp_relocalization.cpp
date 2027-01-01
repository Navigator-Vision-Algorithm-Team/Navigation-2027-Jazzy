// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp_relocalization/structure_support.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{
namespace
{
constexpr std::int64_t kMaxAgeNs = 1'500'000'000;  // 2 Hz 配准，允许间隔三个周期。

void removeInvalidPoints(pcl::PointCloud<pcl::PointXYZ> & cloud)
{
  cloud.erase(std::remove_if(cloud.begin(), cloud.end(),
    [](const auto & point) { return !point.getVector3fMap().allFinite(); }), cloud.end());
}

bool fresh(std::int64_t now_ns, std::int64_t stamp_ns)
{
  return stamp_ns > 0 && stamp_ns <= now_ns && now_ns - stamp_ns <= kMaxAgeNs;
}

bool rigid(const Eigen::Isometry3d & pose)
{
  return pose.matrix().allFinite() && pose.linear().isUnitary(1e-5) &&
         std::abs(pose.linear().determinant() - 1.0) < 1e-5;
}

PlanarPose planar(const Eigen::Isometry3d & pose)
{
  return {pose.translation().x(), pose.translation().y(), std::atan2(pose(1, 0), pose(0, 0))};
}
}  // namespace

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("max_iterations", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("translation_eps", 0.001);
  this->declare_parameter("rotation_eps", 0.001745329252);
  this->declare_parameter("smoothing_alpha", 0.15);
  this->declare_parameter("max_translation_correction", 0.4);
  this->declare_parameter("max_rotation_correction", 0.1745329252);
  this->declare_parameter("auto_initialize", true);
  this->declare_parameter("auto_initialize_min_scans", 5);
  this->declare_parameter("auto_initialize_max_translation_correction", 3.0);
  this->declare_parameter("auto_initialize_max_rotation_correction", 0.7853981634);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("max_iterations", max_iterations_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("translation_eps", translation_eps_);
  this->get_parameter("rotation_eps", rotation_eps_);
  this->get_parameter("smoothing_alpha", smoothing_alpha_);
  this->get_parameter("max_translation_correction", max_translation_correction_);
  this->get_parameter("max_rotation_correction", max_rotation_correction_);
  this->get_parameter("auto_initialize", auto_initialize_);
  this->get_parameter("auto_initialize_min_scans", auto_initialize_min_scans_);
  this->get_parameter(
    "auto_initialize_max_translation_correction", auto_initialize_max_translation_correction_);
  this->get_parameter(
    "auto_initialize_max_rotation_correction", auto_initialize_max_rotation_correction_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  if (declare_parameter("use_known_start", false)) {
    configureKnownStart();
  }

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();
  register_->optimizer.max_iterations = max_iterations_;
  register_->criteria.translation_eps = translation_eps_;
  register_->criteria.rotation_eps = rotation_eps_;

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  // 地图只处理一次。启动时看标定过的结构，跑起来后用整张地图。
  target_ = small_gicp::voxelgrid_sampling_omp<pcl::PointCloud<pcl::PointXYZ>, CovCloud>(
    *global_map_, global_leaf_size_);
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);
  target_tree_ = std::make_shared<CovTree>(target_, small_gicp::KdTreeBuilderOMP(num_threads_));
  if (birth_map_) {
    prepareStructureTarget();
    ready_pub_ = create_publisher<std_msgs::msg::Bool>(
      "localization/ready", rclcpp::QoS(1).reliable().durability_volatile().lifespan(
        rclcpp::Duration::from_seconds(1.5)));
    ready_timer_ = create_wall_timer(
      std::chrono::milliseconds(250), std::bind(&SmallGicpRelocalizationNode::publishReadiness, this));
  }

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "registered_scan", 10,
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));
}

void SmallGicpRelocalizationNode::configureKnownStart()
{
  if (!auto_initialize_ || base_frame_.empty() || lidar_frame_.empty() ||
      base_frame_ == odom_frame_ || base_frame_ == lidar_frame_ ||
      num_neighbors_ < 3 || auto_initialize_min_scans_ < 1) {
    throw std::invalid_argument("Known start requires auto initialization, valid frames and scan counts");
  }
  auto & limits = birth_limits_;
  limits.min_source_points = declare_parameter("birth.min_source_points", limits.min_source_points);
  limits.min_inliers = declare_parameter("birth.min_inliers", limits.min_inliers);
  limits.min_inlier_ratio = declare_parameter("birth.min_inlier_ratio", limits.min_inlier_ratio);
  limits.max_error_per_inlier = declare_parameter(
    "birth.max_error_per_inlier", limits.max_error_per_inlier);
  limits.max_birth_distance = declare_parameter("birth.max_distance", limits.max_birth_distance);
  limits.max_birth_yaw = declare_parameter("birth.max_angle", limits.max_birth_yaw);
  limits.max_batch_distance = declare_parameter("birth.batch_distance", limits.max_batch_distance);
  limits.max_batch_yaw = declare_parameter("birth.batch_yaw", limits.max_batch_yaw);
  limits.required_batches = declare_parameter("birth.required_batches", limits.required_batches);
  birth_pair_distance_ = declare_parameter("birth.pair_distance", 0.25);
  min_structure_inliers_ = declare_parameter("birth.min_points_per_structure", 12);
  if (!(birth_pair_distance_ > 0 && std::isfinite(birth_pair_distance_)) || min_structure_inliers_ < 1) {
    throw std::invalid_argument("Invalid birth pair distance or minimum points per structure");
  }
  birth_quality_.emplace(limits);
  birth_map_ = BirthMap::load(prior_pcd_file_);
}

void SmallGicpRelocalizationNode::prepareStructureTarget()
{
  structure_target_ = std::make_shared<CovCloud>();
  std::vector<std::size_t> counts(birth_map_->structures.size(), 0);
  for (const auto & point : *target_) {
    const int i = birth_map_->structureIndex(point.getVector3fMap().cast<double>());
    if (i >= 0) {
      structure_target_->push_back(point);
      ++counts[i];
    }
  }
  const auto usable = std::count_if(counts.begin(), counts.end(), [this](std::size_t count) {
    return count >= static_cast<std::size_t>(min_structure_inliers_);
  });
  if (usable < 2) {
    throw std::runtime_error("Fewer than two surveyed structures have enough downsampled map points");
  }
  structure_tree_ = std::make_shared<CovTree>(structure_target_, small_gicp::KdTreeBuilderOMP(num_threads_));
}

void SmallGicpRelocalizationNode::verifyBirth(
  const pcl::PointCloud<pcl::PointXYZ> & cloud, const rclcpp::Time & stamp)
{
  const auto ns = stamp.nanoseconds();
  const bool batch_fresh = fresh(now().nanoseconds(), ns);
  if (!batch_fresh || ns - last_birth_batch_ns_ > kMaxAgeNs) {
    birth_quality_->reset();
  }
  last_birth_batch_ns_ = ns;
  if (!batch_fresh) {
    return;
  }
  Eigen::Isometry3d odom_from_base;
  try {
    // 云台可能转过，雷达外参和底盘里程计都要按点云时间查。
    const auto timeout = rclcpp::Duration::from_seconds(0.15);
    tf_buffer_->lookupTransform(base_frame_, lidar_frame_, stamp, timeout);
    odom_from_base = tf2::transformToEigen(
      tf_buffer_->lookupTransform(odom_frame_, base_frame_, stamp, timeout).transform);
  } catch (const tf2::TransformException & ex) {
    birth_quality_->reset();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Birth check waiting for TF: %s", ex.what());
    return;
  }
  if (!rigid(odom_from_base)) {
    birth_quality_->reset();
    return;
  }
  const auto & birth = birth_map_->map_from_birth_base;
  if (!birth_seed_) {
    // 用已知的底盘出生位姿反推 map → odom，后续几批都从同一个初值算起。
    birth_seed_ = birth * odom_from_base.inverse();
  }

  pcl::PointCloud<pcl::PointXYZ> selected;
  selected.reserve(cloud.size());
  for (const auto & point : cloud) {
    if (birth_map_->structureIndex(*birth_seed_ * point.getVector3fMap().cast<double>()) >= 0) {
      selected.push_back(point);
    }
  }

  StartupCandidate candidate{ns, false, 0, 0, 0, {}};
  Eigen::Isometry3d map_from_odom = *birth_seed_;
  std::size_t structures = 0;
  if (!selected.empty()) {
    const auto source = small_gicp::voxelgrid_sampling_omp<pcl::PointCloud<pcl::PointXYZ>, CovCloud>(
      selected, registered_leaf_size_);
    candidate.source_points = source->size();
    if (source->size() >= static_cast<size_t>(std::max(num_neighbors_, birth_limits_.min_source_points))) {
      small_gicp::estimate_covariances_omp(*source, num_neighbors_, num_threads_);
      register_->reduction.num_threads = num_threads_;
      register_->rejector.max_dist_sq = birth_pair_distance_ * birth_pair_distance_;
      const auto fit = register_->align(*structure_target_, *source, *structure_tree_, *birth_seed_);
      candidate.inliers = fit.num_inliers;
      candidate.error = fit.error;
      if (fit.converged && rigid(fit.T_target_source)) {
        map_from_odom = fit.T_target_source;
        const Eigen::Isometry3d map_from_base = map_from_odom * odom_from_base;
        const Eigen::Isometry3d departure = birth.inverse() * map_from_base;
        // 只看到一面墙时，沿墙滑动也可能收敛。至少再找一处固定结构。
        structures = countMatchedStructures(
          *source, map_from_odom, *structure_target_, *structure_tree_, *birth_map_,
          register_->rejector.max_dist_sq, min_structure_inliers_);
        candidate.map_to_base = planar(map_from_base);
        candidate.converged = structures >= 2 &&
          departure.translation().norm() <= birth_limits_.max_birth_distance &&
          Eigen::AngleAxisd(departure.rotation()).angle() <= birth_limits_.max_birth_yaw;
      }
    }
  }
  if (!fresh(now().nanoseconds(), ns)) {
    candidate.converged = false;
  }
  if (!birth_quality_->observe(candidate, planar(birth))) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "Birth check %d/%d: structures=%zu source=%zu inliers=%zu cost/inlier=%.4f",
      birth_quality_->streak(), birth_limits_.required_batches, structures, candidate.source_points,
      candidate.inliers, candidate.inliers ? candidate.error / candidate.inliers : -1.0);
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  previous_result_t_ = result_t_ = map_from_odom;
  accepted_stamp_ns_ = ns;
  initial_pose_received_ = true;
  ++pose_generation_;
  RCLCPP_INFO(get_logger(), "Birth verified: map chassis x=%.3f y=%.3f yaw=%.3f rad",
    candidate.map_to_base.x, candidate.map_to_base.y, candidate.map_to_base.yaw);
}

void SmallGicpRelocalizationNode::publishReadiness()
{
  std_msgs::msg::Bool status;
  std::lock_guard<std::mutex> lock(state_mutex_);
  status.data = fresh(now().nanoseconds(), accepted_stamp_ns_);
  ready_pub_->publish(status);
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    if (birth_map_) {
      throw std::runtime_error("Cannot load calibrated PCD: " + file_name);
    }
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  if (birth_map_) {
    // PCD 用建图时的 camera_init。当前云台角度只影响实时点云。
    pcl::transformPointCloud(*global_map_, *global_map_, birth_map_->map_from_pcd);
    removeInvalidPoints(*global_map_);
    if (global_map_->size() < static_cast<size_t>(num_neighbors_)) {
      throw std::runtime_error("Calibrated PCD has too few finite points: " + file_name);
    }
    return;
  }

  // 普通地图沿用启动时的雷达安装关系，把 PCD 对齐到 odom。
  Eigen::Affine3d odom_to_lidar_odom;
  while (true) {
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
      odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
      RCLCPP_INFO_STREAM(
        this->get_logger(), "odom_to_lidar_odom: translation = "
                              << odom_to_lidar_odom.translation().transpose() << ", rpy = "
                              << odom_to_lidar_odom.rotation().eulerAngles(0, 1, 2).transpose());
      break;
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
  pcl::transformPointCloud(*global_map_, *global_map_, odom_to_lidar_odom);
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan);

  std::lock_guard<std::mutex> lock(state_mutex_);
  if (birth_map_) {
    const auto ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (msg->header.frame_id != odom_frame_ || ns <= last_scan_time_.nanoseconds() ||
        !fresh(now().nanoseconds(), ns)) {
      return;
    }
    removeInvalidPoints(*scan);
    if (scan->empty()) {
      return;
    }
    if (ns - last_scan_time_.nanoseconds() > kMaxAgeNs) {
      accumulated_cloud_->clear();
      auto_initialize_scan_count_ = 0;
    }
  }
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;
  if (!initial_pose_received_ && !auto_initialize_) {
    return;
  }
  *accumulated_cloud_ += *scan;
  if (!initial_pose_received_) {
    ++auto_initialize_scan_count_;
  }
}

void SmallGicpRelocalizationNode::performRegistration()
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr registration_cloud;
  Eigen::Isometry3d initial_guess;
  uint64_t pose_generation;
  bool auto_initialization_in_progress;
  bool verifying_birth = false;
  rclcpp::Time batch_stamp;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initial_pose_received_) {
      if (
        !auto_initialize_ ||
        auto_initialize_scan_count_ < static_cast<size_t>(auto_initialize_min_scans_)) {
        return;
      }

      if (birth_map_) {
        verifying_birth = true;
        auto_initialize_scan_count_ = 0;
      } else {
        // 没有出生点标定时，先假设车停在建图原点，再由 GICP 修正。
        previous_result_t_ = result_t_ = Eigen::Isometry3d::Identity();
        initial_pose_received_ = true;
        auto_initialization_in_progress_ = true;
        ++pose_generation_;
        RCLCPP_INFO(
          this->get_logger(),
          "Auto-initialized at the map origin after %zu registered scans; starting GICP",
          auto_initialize_scan_count_);
      }
    }
    if (accumulated_cloud_->empty()) {
      return;
    }
    registration_cloud = accumulated_cloud_;
    batch_stamp = last_scan_time_;
    accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    initial_guess = previous_result_t_;
    pose_generation = pose_generation_;
    auto_initialization_in_progress = auto_initialization_in_progress_;
  }

  if (verifying_birth) {
    verifyBirth(*registration_cloud, batch_stamp);
    return;
  }
  source_ = small_gicp::voxelgrid_sampling_omp<pcl::PointCloud<pcl::PointXYZ>, CovCloud>(
    *registration_cloud, registered_leaf_size_);
  if (!source_ || source_->empty()) {
    return;
  }
  // 配准只查目标地图的树，实时点云算完协方差就能直接参与匹配。
  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;

  auto result = register_->align(*target_, *source_, *target_tree_, initial_guess);

  if (!result.converged || (birth_map_ &&
      (!rigid(result.T_target_source) || !birth_limits_.supported(
        source_->size(), result.num_inliers, result.error)))) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "GICP did not converge: iterations=%zu source=%zu inliers=%zu error=%.3f",
      result.iterations + 1, source_->size(), result.num_inliers, result.error);
    return;
  }

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 5000,
    "GICP converged: iterations=%zu source=%zu inliers=%zu error=%.3f", result.iterations + 1,
    source_->size(), result.num_inliers, result.error);

  const double translation_correction =
    (result.T_target_source.translation() - initial_guess.translation()).norm();
  const double rotation_correction =
    Eigen::AngleAxisd(initial_guess.rotation().transpose() * result.T_target_source.rotation())
      .angle();
  const double max_translation_correction = auto_initialization_in_progress
                                              ? auto_initialize_max_translation_correction_
                                              : max_translation_correction_;
  const double max_rotation_correction = auto_initialization_in_progress
                                           ? auto_initialize_max_rotation_correction_
                                           : max_rotation_correction_;
  if (
    translation_correction > max_translation_correction ||
    rotation_correction > max_rotation_correction) {
    RCLCPP_WARN(
      this->get_logger(), "Rejected GICP jump: translation=%.3f m rotation=%.2f deg",
      translation_correction, rotation_correction * 57.2957795131);
    return;
  }

  Eigen::Isometry3d smoothed_result = Eigen::Isometry3d::Identity();
  smoothed_result.translation() =
    initial_guess.translation() +
    smoothing_alpha_ * (result.T_target_source.translation() - initial_guess.translation());
  const Eigen::Quaterniond previous_rotation(initial_guess.rotation());
  const Eigen::Quaterniond measured_rotation(result.T_target_source.rotation());
  smoothed_result.linear() =
    previous_rotation.slerp(smoothing_alpha_, measured_rotation).normalized().toRotationMatrix();

  std::lock_guard<std::mutex> lock(state_mutex_);
  if (pose_generation != pose_generation_) {
    return;
  }
  result_t_ = previous_result_t_ = smoothed_result;
  if (birth_map_) {
    accepted_stamp_ns_ = batch_stamp.nanoseconds();
  }
  if (
    auto_initialization_in_progress_ && translation_correction <= max_translation_correction_ &&
    rotation_correction <= max_rotation_correction_) {
    auto_initialization_in_progress_ = false;
    RCLCPP_INFO(this->get_logger(), "Automatic GICP initialization is complete");
  }
}

void SmallGicpRelocalizationNode::publishTransform()
{
  Eigen::Isometry3d result;
  rclcpp::Time stamp;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initial_pose_received_) {
      return;
    }
    result = result_t_;
    stamp = last_scan_time_;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  // TF 时间向前留 100 ms，给后续查询留出余量。
  transform_stamped.header.stamp = stamp + rclcpp::Duration::from_seconds(0.1);
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = result.translation();
  const Eigen::Quaterniond rotation(result.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  if (birth_map_) {
    RCLCPP_WARN(get_logger(), "Ignoring initialpose while surveyed birth localization is enabled");
    return;
  }
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  std::string scan_frame;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    scan_frame = current_scan_frame_id_;
  }
  if (scan_frame.empty()) {
    RCLCPP_WARN(
      this->get_logger(), "Cannot apply initial pose before receiving a registered scan.");
    return;
  }

  try {
    auto transform = tf_buffer_->lookupTransform(robot_base_frame_, scan_frame, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    std::lock_guard<std::mutex> lock(state_mutex_);
    previous_result_t_ = result_t_ = map_to_odom;
    accumulated_cloud_->clear();
    initial_pose_received_ = true;
    auto_initialization_in_progress_ = false;
    auto_initialize_scan_count_ = 0;
    ++pose_generation_;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), scan_frame.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
