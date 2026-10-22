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

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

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

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);

  // Estimate covariances of points
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);

  // Create KdTree for target
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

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

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  // NOTE: Transform global pcd_map (based on `lidar_odom` frame) to the `odom` frame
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
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!initial_pose_received_) {
      if (
        !auto_initialize_ ||
        auto_initialize_scan_count_ < static_cast<size_t>(auto_initialize_min_scans_)) {
        return;
      }

      // Point-LIO and the saved PCD both begin at their mapping origin.  Start
      // GICP from that shared origin after a short static scan accumulation.
      previous_result_t_ = result_t_ = Eigen::Isometry3d::Identity();
      initial_pose_received_ = true;
      auto_initialization_in_progress_ = true;
      ++pose_generation_;
      RCLCPP_INFO(
        this->get_logger(),
        "Auto-initialized at the map origin after %zu registered scans; starting GICP",
        auto_initialize_scan_count_);
    }
    if (accumulated_cloud_->empty()) {
      return;
    }
    registration_cloud = accumulated_cloud_;
    accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    initial_guess = previous_result_t_;
    pose_generation = pose_generation_;
    auto_initialization_in_progress = auto_initialization_in_progress_;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *registration_cloud, registered_leaf_size_);

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (!source_ || !source_tree_) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;

  auto result = register_->align(*target_, *source_, *target_tree_, initial_guess);

  if (!result.converged) {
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
  // `+ 0.1` means transform into future. according to https://robotics.stackexchange.com/a/96615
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
