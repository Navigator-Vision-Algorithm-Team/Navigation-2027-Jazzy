// Copyright 2025 Lihan Chen
// Copyright 2024 Hongbiao Zhu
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
//
// Original work based on sensor_scan_generation package by Hongbiao Zhu.

#include "terrain_analysis/terrain_analysis.hpp"

#include <cmath>

#include "pcl_conversions/pcl_conversions.h"
#include "pcl_ros/transforms.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace terrain_analysis
{

TerrainAnalysisNode::TerrainAnalysisNode(const rclcpp::NodeOptions & options)
: Node("terrain_analysis", options)
{
  declare_parameter<std::string>("sensor_frame", sensor_frame_);
  declare_parameter<double>("scan_voxel_size", scan_voxel_size_);
  declare_parameter<double>("decay_time", decay_time_);
  declare_parameter<double>("no_decay_dis", no_decay_dis_);
  declare_parameter<double>("clearing_dis", clearing_dis_);
  declare_parameter<bool>("use_sorting", use_sorting_);
  declare_parameter<double>("quantile_z", quantile_z_);
  declare_parameter<bool>("consider_drop", consider_drop_);
  declare_parameter<bool>("limit_ground_lift", limit_ground_lift_);
  declare_parameter<double>("max_ground_lift", max_ground_lift_);
  declare_parameter<bool>("clear_dy_obs", clear_dy_obs_);
  declare_parameter<double>("min_dy_obs_dis", min_dy_obs_dis_);
  declare_parameter<double>("min_dy_obs_angle", min_dy_obs_angle_);
  declare_parameter<double>("min_dy_obs_rel_z", min_dy_obs_rel_z_);
  declare_parameter<double>("abs_dy_obs_rel_z_thre", abs_dy_obs_rel_z_thre_);
  declare_parameter<double>("min_dy_obs_vfov", min_dy_obs_vfov_);
  declare_parameter<double>("max_dy_obs_vfov", max_dy_obs_vfov_);
  declare_parameter<int>("min_dy_obs_point_num", min_dy_obs_point_num_);
  declare_parameter<bool>("no_data_obstacle", no_data_obstacle_);
  declare_parameter<int>("no_data_block_skip_num", no_data_block_skip_num_);
  declare_parameter<int>("min_block_point_num", min_block_point_num_);
  declare_parameter<double>("vehicle_height", vehicle_height_);
  declare_parameter<int>("voxel_point_update_thre", voxel_point_update_thre_);
  declare_parameter<double>("voxel_time_update_thre", voxel_time_update_thre_);
  declare_parameter<double>("min_rel_z", min_rel_z_);
  declare_parameter<double>("max_rel_z", max_rel_z_);
  declare_parameter<double>("dis_ratio_z", dis_ratio_z_);

  // ---- 视觉补盲（任务一，方案 N4）----
  declare_parameter<bool>("vision_cloud_enable", vision_cloud_enable_);
  declare_parameter<std::string>("vision_cloud_topic", vision_cloud_topic_);
  declare_parameter<std::string>("vision_frame", vision_frame_);
  declare_parameter<double>("vision_intensity", vision_intensity_);
  declare_parameter<double>("vision_voxel_size", vision_voxel_size_);
  declare_parameter<double>("vision_max_range", vision_max_range_);
  declare_parameter<double>("vision_timeout", vision_timeout_);
  declare_parameter<std::vector<double>>("vision_yaw_offset_xyz", vision_yaw_offset_xyz_);
  declare_parameter<std::vector<double>>("vision_yaw_offset_rpy", vision_yaw_offset_rpy_);

  get_parameter("sensor_frame", sensor_frame_);
  get_parameter("scan_voxel_size", scan_voxel_size_);
  get_parameter("decay_time", decay_time_);
  get_parameter("no_decay_dis", no_decay_dis_);
  get_parameter("clearing_dis", clearing_dis_);
  get_parameter("use_sorting", use_sorting_);
  get_parameter("quantile_z", quantile_z_);
  get_parameter("consider_drop", consider_drop_);
  get_parameter("limit_ground_lift", limit_ground_lift_);
  get_parameter("max_ground_lift", max_ground_lift_);
  get_parameter("clear_dy_obs", clear_dy_obs_);
  get_parameter("min_dy_obs_dis", min_dy_obs_dis_);
  get_parameter("min_dy_obs_angle", min_dy_obs_angle_);
  get_parameter("min_dy_obs_rel_z", min_dy_obs_rel_z_);
  get_parameter("abs_dy_obs_rel_z_thre", abs_dy_obs_rel_z_thre_);
  get_parameter("min_dy_obs_vfov", min_dy_obs_vfov_);
  get_parameter("max_dy_obs_vfov", max_dy_obs_vfov_);
  get_parameter("min_dy_obs_point_num", min_dy_obs_point_num_);
  get_parameter("no_data_obstacle", no_data_obstacle_);
  get_parameter("no_data_block_skip_num", no_data_block_skip_num_);
  get_parameter("min_block_point_num", min_block_point_num_);
  get_parameter("vehicle_height", vehicle_height_);
  get_parameter("voxel_point_update_thre", voxel_point_update_thre_);
  get_parameter("voxel_time_update_thre", voxel_time_update_thre_);
  get_parameter("min_rel_z", min_rel_z_);
  get_parameter("max_rel_z", max_rel_z_);
  get_parameter("dis_ratio_z", dis_ratio_z_);

  // ---- 视觉补盲（任务一，方案 N4）----
  get_parameter("vision_cloud_enable", vision_cloud_enable_);
  get_parameter("vision_cloud_topic", vision_cloud_topic_);
  get_parameter("vision_frame", vision_frame_);
  get_parameter("vision_intensity", vision_intensity_);
  get_parameter("vision_voxel_size", vision_voxel_size_);
  get_parameter("vision_max_range", vision_max_range_);
  get_parameter("vision_timeout", vision_timeout_);
  get_parameter("vision_yaw_offset_xyz", vision_yaw_offset_xyz_);
  get_parameter("vision_yaw_offset_rpy", vision_yaw_offset_rpy_);

  // 长度保护：配置写错时不要让后面越界
  if (vision_yaw_offset_xyz_.size() != 3u) {
    RCLCPP_WARN(get_logger(), "vision_yaw_offset_xyz 需要 3 个数，已重置为 0");
    vision_yaw_offset_xyz_.assign(3, 0.0);
  }
  if (vision_yaw_offset_rpy_.size() != 3u) {
    RCLCPP_WARN(get_logger(), "vision_yaw_offset_rpy 需要 3 个数，已重置为 0");
    vision_yaw_offset_rpy_.assign(3, 0.0);
  }

  laser_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  laser_cloud_crop_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  laser_cloud_dwz_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  terrain_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  terrain_cloud_elev_ = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  for (auto & i : terrain_voxel_cloud_) {
    i = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  }

  odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "lidar_odometry", 5,
    std::bind(&TerrainAnalysisNode::odometryHandler, this, std::placeholders::_1));
  laser_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "registered_scan", 5,
    std::bind(&TerrainAnalysisNode::laserCloudHandler, this, std::placeholders::_1));
  joystick_sub_ = create_subscription<sensor_msgs::msg::Joy>(
    "joy", 5, std::bind(&TerrainAnalysisNode::joystickHandler, this, std::placeholders::_1));
  clearing_sub_ = create_subscription<example_interfaces::msg::Float32>(
    "map_clearing", 5,
    std::bind(&TerrainAnalysisNode::clearingHandler, this, std::placeholders::_1));
  terrain_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("terrain_map", 2);

  // ---- 视觉补盲（任务一，方案 N1~N3）----
  // TF 只用来取一次静态外参 T_front_mid360 <- gimbal_yaw：
  // 两者都固连在大yaw 板上，这条边与云台关节角无关，查一次即可，
  // 之后每帧只用 odom_ + 这个常量，不做动态 TF 查询。
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  vision_voxel_.setLeafSize(
    static_cast<float>(vision_voxel_size_), static_cast<float>(vision_voxel_size_),
    static_cast<float>(vision_voxel_size_));

  if (vision_cloud_enable_) {
    vision_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      vision_cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TerrainAnalysisNode::visionCloudHandler, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(),
      "视觉补盲已启用: topic=%s frame=%s max_range=%.1fm voxel=%.2fm intensity=%.2f timeout=%.1fs",
      vision_cloud_topic_.c_str(), vision_frame_.c_str(), vision_max_range_, vision_voxel_size_,
      vision_intensity_, vision_timeout_);
  } else {
    RCLCPP_INFO(get_logger(), "视觉补盲未启用 (vision_cloud_enable=false)");
  }

  for (auto & i : terrain_voxel_cloud_) {
    i = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  }

  down_size_filter_.setLeafSize(scan_voxel_size_, scan_voxel_size_, scan_voxel_size_);
}

void TerrainAnalysisNode::odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom)
{
  odom_ = *odom;
  double roll, pitch, yaw;
  geometry_msgs::msg::Quaternion geo_quat = odom->pose.pose.orientation;
  tf2::Matrix3x3(tf2::Quaternion(geo_quat.x, geo_quat.y, geo_quat.z, geo_quat.w))
    .getRPY(roll, pitch, yaw);

  sin_vehicle_roll_ = sin(roll);
  cos_vehicle_roll_ = cos(roll);
  sin_vehicle_pitch_ = sin(pitch);
  cos_vehicle_pitch_ = cos(pitch);
  sin_vehicle_yaw_ = sin(yaw);
  cos_vehicle_yaw_ = cos(yaw);

  if (no_data_inited_ == 0) {
    vehicle_x_rec_ = odom_.pose.pose.position.x;
    vehicle_y_rec_ = odom_.pose.pose.position.y;
    no_data_inited_ = 1;
  }
  if (no_data_inited_ == 1) {
    float dis = sqrt(
      (odom_.pose.pose.position.x - vehicle_x_rec_) *
        (odom_.pose.pose.position.x - vehicle_x_rec_) +
      (odom_.pose.pose.position.y - vehicle_y_rec_) *
        (odom_.pose.pose.position.y - vehicle_y_rec_));
    if (dis >= no_decay_dis_) no_data_inited_ = 2;
  }
}

void TerrainAnalysisNode::laserCloudHandler(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr laserCloud)
{
  laser_cloud_time_ = rclcpp::Time(laserCloud->header.stamp).seconds();
  if (!system_inited_) {
    system_init_time_ = laser_cloud_time_;
    system_inited_ = true;
  }

  laser_cloud_->clear();
  pcl::fromROSMsg(*laserCloud, *laser_cloud_);

  pcl::PointXYZI point;
  laser_cloud_crop_->clear();
  int laser_cloud_size = laser_cloud_->points.size();
  for (int i = 0; i < laser_cloud_size; i++) {
    point = laser_cloud_->points[i];

    float point_x = point.x;
    float point_y = point.y;
    float point_z = point.z;

    float dis = sqrt(
      (point_x - odom_.pose.pose.position.x) * (point_x - odom_.pose.pose.position.x) +
      (point_y - odom_.pose.pose.position.y) * (point_y - odom_.pose.pose.position.y));
    if (
      point_z - odom_.pose.pose.position.z > min_rel_z_ - dis_ratio_z_ * dis &&
      point_z - odom_.pose.pose.position.z < max_rel_z_ + dis_ratio_z_ * dis &&
      dis < terrain_voxel_size_ * (terrain_voxel_half_width_ + 1)) {
      point.x = point_x;
      point.y = point_y;
      point.z = point_z;
      point.intensity = laser_cloud_time_ - system_init_time_;
      laser_cloud_crop_->push_back(point);
    }
  }

  processLaserCloud();
}

void TerrainAnalysisNode::joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr joy)
{
  if (joy->buttons[5] > 0.5) {
    no_data_inited_ = 0;
    clearing_cloud_ = true;
  }
}

void TerrainAnalysisNode::clearingHandler(
  const example_interfaces::msg::Float32::ConstSharedPtr dis)
{
  no_data_inited_ = 0;
  clearing_dis_ = dis->data;
  clearing_cloud_ = true;
}

void TerrainAnalysisNode::processLaserCloud()
{
  // terrain voxel roll over
  float terrain_voxel_cen_x = terrain_voxel_size_ * terrain_voxel_shift_x_;
  float terrain_voxel_cen_y = terrain_voxel_size_ * terrain_voxel_shift_y_;

  while (odom_.pose.pose.position.x - terrain_voxel_cen_x < -terrain_voxel_size_) {
    for (int ind_y = 0; ind_y < terrain_voxel_width_; ind_y++) {
      auto terrain_voxel_cloud_ptr =
        terrain_voxel_cloud_[terrain_voxel_width_ * (terrain_voxel_width_ - 1) + ind_y];
      for (int ind_x = terrain_voxel_width_ - 1; ind_x >= 1; ind_x--) {
        terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + ind_y] =
          terrain_voxel_cloud_[terrain_voxel_width_ * (ind_x - 1) + ind_y];
      }
      terrain_voxel_cloud_[ind_y] = terrain_voxel_cloud_ptr;
      terrain_voxel_cloud_[ind_y]->clear();
    }
    terrain_voxel_shift_x_--;
    terrain_voxel_cen_x = terrain_voxel_size_ * terrain_voxel_shift_x_;
  }

  while (odom_.pose.pose.position.x - terrain_voxel_cen_x > terrain_voxel_size_) {
    for (int ind_y = 0; ind_y < terrain_voxel_width_; ind_y++) {
      auto terrain_voxel_cloud_ptr = terrain_voxel_cloud_[ind_y];
      for (int ind_x = 0; ind_x < terrain_voxel_width_ - 1; ind_x++) {
        terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + ind_y] =
          terrain_voxel_cloud_[terrain_voxel_width_ * (ind_x + 1) + ind_y];
      }
      terrain_voxel_cloud_[terrain_voxel_width_ * (terrain_voxel_width_ - 1) + ind_y] =
        terrain_voxel_cloud_ptr;
      terrain_voxel_cloud_[terrain_voxel_width_ * (terrain_voxel_width_ - 1) + ind_y]->clear();
    }
    terrain_voxel_shift_x_++;
    terrain_voxel_cen_x = terrain_voxel_size_ * terrain_voxel_shift_x_;
  }

  while (odom_.pose.pose.position.y - terrain_voxel_cen_y < -terrain_voxel_size_) {
    for (int ind_x = 0; ind_x < terrain_voxel_width_; ind_x++) {
      auto terrain_voxel_cloud_ptr =
        terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + (terrain_voxel_width_ - 1)];
      for (int ind_y = terrain_voxel_width_ - 1; ind_y >= 1; ind_y--) {
        terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + ind_y] =
          terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + (ind_y - 1)];
      }
      terrain_voxel_cloud_[terrain_voxel_width_ * ind_x] = terrain_voxel_cloud_ptr;
      terrain_voxel_cloud_[terrain_voxel_width_ * ind_x]->clear();
    }
    terrain_voxel_shift_y_--;
    terrain_voxel_cen_y = terrain_voxel_size_ * terrain_voxel_shift_y_;
  }

  while (odom_.pose.pose.position.y - terrain_voxel_cen_y > terrain_voxel_size_) {
    for (int ind_x = 0; ind_x < terrain_voxel_width_; ind_x++) {
      auto terrain_voxel_cloud_ptr = terrain_voxel_cloud_[terrain_voxel_width_ * ind_x];
      for (int ind_y = 0; ind_y < terrain_voxel_width_ - 1; ind_y++) {
        terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + ind_y] =
          terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + (ind_y + 1)];
      }
      terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + (terrain_voxel_width_ - 1)] =
        terrain_voxel_cloud_ptr;
      terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + (terrain_voxel_width_ - 1)]->clear();
    }
    terrain_voxel_shift_y_++;
    terrain_voxel_cen_y = terrain_voxel_size_ * terrain_voxel_shift_y_;
  }

  // stack registered laser scans
  pcl::PointXYZI point;
  int laser_cloud_crop_size = laser_cloud_crop_->points.size();
  for (int i = 0; i < laser_cloud_crop_size; i++) {
    point = laser_cloud_crop_->points[i];

    int ind_x =
      static_cast<int>(
        (point.x - odom_.pose.pose.position.x + terrain_voxel_size_ / 2) / terrain_voxel_size_) +
      terrain_voxel_half_width_;
    int ind_y =
      static_cast<int>(
        (point.y - odom_.pose.pose.position.y + terrain_voxel_size_ / 2) / terrain_voxel_size_) +
      terrain_voxel_half_width_;

    if (point.x - odom_.pose.pose.position.x + terrain_voxel_size_ / 2 < 0) ind_x--;
    if (point.y - odom_.pose.pose.position.y + terrain_voxel_size_ / 2 < 0) ind_y--;

    if (ind_x >= 0 && ind_x < terrain_voxel_width_ && ind_y >= 0 && ind_y < terrain_voxel_width_) {
      terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + ind_y]->push_back(point);
      terrain_voxel_update_num_[terrain_voxel_width_ * ind_x + ind_y]++;
    }
  }

  for (int ind = 0; ind < terrain_voxel_num_; ind++) {
    if (
      terrain_voxel_update_num_[ind] >= voxel_point_update_thre_ ||
      laser_cloud_time_ - system_init_time_ - terrain_voxel_update_time_[ind] >=
        voxel_time_update_thre_ ||
      clearing_cloud_) {
      auto terrain_voxel_cloud_ptr = terrain_voxel_cloud_[ind];

      laser_cloud_dwz_->clear();
      down_size_filter_.setInputCloud(terrain_voxel_cloud_ptr);
      down_size_filter_.filter(*laser_cloud_dwz_);

      terrain_voxel_cloud_ptr->clear();
      int laser_cloud_dwz_size = laser_cloud_dwz_->points.size();
      for (int i = 0; i < laser_cloud_dwz_size; i++) {
        point = laser_cloud_dwz_->points[i];
        float dis = sqrt(
          (point.x - odom_.pose.pose.position.x) * (point.x - odom_.pose.pose.position.x) +
          (point.y - odom_.pose.pose.position.y) * (point.y - odom_.pose.pose.position.y));
        if (
          point.z - odom_.pose.pose.position.z > min_rel_z_ - dis_ratio_z_ * dis &&
          point.z - odom_.pose.pose.position.z < max_rel_z_ + dis_ratio_z_ * dis &&
          (laser_cloud_time_ - system_init_time_ - point.intensity < decay_time_ ||
           dis < no_decay_dis_) &&
          (dis >= clearing_dis_ || !clearing_cloud_)) {
          terrain_voxel_cloud_ptr->push_back(point);
        }
      }

      terrain_voxel_update_num_[ind] = 0;
      terrain_voxel_update_time_[ind] = laser_cloud_time_ - system_init_time_;
    }
  }

  terrain_cloud_->clear();
  for (int ind_x = terrain_voxel_half_width_ - 5; ind_x <= terrain_voxel_half_width_ + 5; ind_x++) {
    for (int ind_y = terrain_voxel_half_width_ - 5; ind_y <= terrain_voxel_half_width_ + 5;
         ind_y++) {
      *terrain_cloud_ += *terrain_voxel_cloud_[terrain_voxel_width_ * ind_x + ind_y];
    }
  }

  // estimate ground and compute elevation for each point
  for (int i = 0; i < planar_voxel_num_; i++) {
    planar_voxel_elev_[i] = 0;
    planar_voxel_edge_[i] = 0;
    planar_voxel_dy_obs_[i] = 0;
    planar_point_elev_[i].clear();
  }

  int terrain_cloud_size = terrain_cloud_->points.size();
  for (int i = 0; i < terrain_cloud_size; i++) {
    point = terrain_cloud_->points[i];

    int ind_x =
      static_cast<int>(
        (point.x - odom_.pose.pose.position.x + planar_voxel_size_ / 2) / planar_voxel_size_) +
      planar_voxel_half_width_;
    int ind_y =
      static_cast<int>(
        (point.y - odom_.pose.pose.position.y + planar_voxel_size_ / 2) / planar_voxel_size_) +
      planar_voxel_half_width_;

    if (point.x - odom_.pose.pose.position.x + planar_voxel_size_ / 2 < 0) ind_x--;
    if (point.y - odom_.pose.pose.position.y + planar_voxel_size_ / 2 < 0) ind_y--;

    if (
      point.z - odom_.pose.pose.position.z > min_rel_z_ &&
      point.z - odom_.pose.pose.position.z < max_rel_z_) {
      for (int d_x = -1; d_x <= 1; d_x++) {
        for (int d_y = -1; d_y <= 1; d_y++) {
          if (
            ind_x + d_x >= 0 && ind_x + d_x < planar_voxel_width_ && ind_y + d_y >= 0 &&
            ind_y + d_y < planar_voxel_width_) {
            planar_point_elev_[planar_voxel_width_ * (ind_x + d_x) + ind_y + d_y].push_back(
              point.z);
          }
        }
      }
    }

    if (clear_dy_obs_) {
      if (ind_x >= 0 && ind_x < planar_voxel_width_ && ind_y >= 0 && ind_y < planar_voxel_width_) {
        float point_x1 = point.x - odom_.pose.pose.position.x;
        float point_y1 = point.y - odom_.pose.pose.position.y;
        float point_z1 = point.z - odom_.pose.pose.position.z;

        float dis1 = sqrt(point_x1 * point_x1 + point_y1 * point_y1);
        if (dis1 > min_dy_obs_dis_) {
          float angle1 = atan2(point_z1 - min_dy_obs_rel_z_, dis1) * 180.0 / M_PI;
          if (angle1 > min_dy_obs_angle_) {
            float point_x2 = point_x1 * cos_vehicle_yaw_ + point_y1 * sin_vehicle_yaw_;
            float point_y2 = -point_x1 * sin_vehicle_yaw_ + point_y1 * cos_vehicle_yaw_;
            float point_z2 = point_z1;

            float point_x3 = point_x2 * cos_vehicle_pitch_ - point_z2 * sin_vehicle_pitch_;
            float point_y3 = point_y2;
            float point_z3 = point_x2 * sin_vehicle_pitch_ + point_z2 * cos_vehicle_pitch_;

            float point_x4 = point_x3;
            float point_y4 = point_y3 * cos_vehicle_roll_ + point_z3 * sin_vehicle_roll_;
            float point_z4 = -point_y3 * sin_vehicle_roll_ + point_z3 * cos_vehicle_roll_;

            float dis4 = sqrt(point_x4 * point_x4 + point_y4 * point_y4);
            float angle4 = atan2(point_z4, dis4) * 180.0 / M_PI;
            if (
              (angle4 > min_dy_obs_vfov_ && angle4 < max_dy_obs_vfov_) ||
              fabs(point_z4) < abs_dy_obs_rel_z_thre_) {
              planar_voxel_dy_obs_[planar_voxel_width_ * ind_x + ind_y]++;
            }
          }
        } else {
          planar_voxel_dy_obs_[planar_voxel_width_ * ind_x + ind_y] += min_dy_obs_point_num_;
        }
      }
    }
  }

  if (clear_dy_obs_) {
    for (int i = 0; i < laser_cloud_crop_size; i++) {
      point = laser_cloud_crop_->points[i];

      int ind_x =
        static_cast<int>(
          (point.x - odom_.pose.pose.position.x + planar_voxel_size_ / 2) / planar_voxel_size_) +
        planar_voxel_half_width_;
      int ind_y =
        static_cast<int>(
          (point.y - odom_.pose.pose.position.y + planar_voxel_size_ / 2) / planar_voxel_size_) +
        planar_voxel_half_width_;

      if (point.x - odom_.pose.pose.position.x + planar_voxel_size_ / 2 < 0) ind_x--;
      if (point.y - odom_.pose.pose.position.y + planar_voxel_size_ / 2 < 0) ind_y--;

      if (ind_x >= 0 && ind_x < planar_voxel_width_ && ind_y >= 0 && ind_y < planar_voxel_width_) {
        float point_x1 = point.x - odom_.pose.pose.position.x;
        float point_y1 = point.y - odom_.pose.pose.position.y;
        float point_z1 = point.z - odom_.pose.pose.position.z;

        float dis1 = sqrt(point_x1 * point_x1 + point_y1 * point_y1);
        float angle1 = atan2(point_z1 - min_dy_obs_rel_z_, dis1) * 180.0 / M_PI;
        if (angle1 > min_dy_obs_angle_) {
          planar_voxel_dy_obs_[planar_voxel_width_ * ind_x + ind_y] = 0;
        }
      }
    }
  }

  if (use_sorting_) {
    for (int i = 0; i < planar_voxel_num_; i++) {
      int planar_point_elev_size = planar_point_elev_[i].size();
      if (planar_point_elev_size > 0) {
        std::sort(planar_point_elev_[i].begin(), planar_point_elev_[i].end());

        int quantile_id = static_cast<int>(quantile_z_ * planar_point_elev_size);
        if (quantile_id < 0)
          quantile_id = 0;
        else if (quantile_id >= planar_point_elev_size)
          quantile_id = planar_point_elev_size - 1;

        if (
          planar_point_elev_[i][quantile_id] > planar_point_elev_[i][0] + max_ground_lift_ &&
          limit_ground_lift_) {
          planar_voxel_elev_[i] = planar_point_elev_[i][0] + max_ground_lift_;
        } else {
          planar_voxel_elev_[i] = planar_point_elev_[i][quantile_id];
        }
      }
    }
  } else {
    for (int i = 0; i < planar_voxel_num_; i++) {
      int planar_point_elev_size = planar_point_elev_[i].size();
      if (planar_point_elev_size > 0) {
        float min_z = 1000.0;
        int min_id = -1;
        for (int j = 0; j < planar_point_elev_size; j++) {
          if (planar_point_elev_[i][j] < min_z) {
            min_z = planar_point_elev_[i][j];
            min_id = j;
          }
        }

        if (min_id != -1) {
          planar_voxel_elev_[i] = planar_point_elev_[i][min_id];
        }
      }
    }
  }

  terrain_cloud_elev_->clear();
  int terrain_cloud_elev_size = 0;
  for (int i = 0; i < terrain_cloud_size; i++) {
    point = terrain_cloud_->points[i];
    if (
      point.z - odom_.pose.pose.position.z > min_rel_z_ &&
      point.z - odom_.pose.pose.position.z < max_rel_z_) {
      int ind_x =
        static_cast<int>(
          (point.x - odom_.pose.pose.position.x + planar_voxel_size_ / 2) / planar_voxel_size_) +
        planar_voxel_half_width_;
      int ind_y =
        static_cast<int>(
          (point.y - odom_.pose.pose.position.y + planar_voxel_size_ / 2) / planar_voxel_size_) +
        planar_voxel_half_width_;

      if (point.x - odom_.pose.pose.position.x + planar_voxel_size_ / 2 < 0) ind_x--;
      if (point.y - odom_.pose.pose.position.y + planar_voxel_size_ / 2 < 0) ind_y--;

      if (ind_x >= 0 && ind_x < planar_voxel_width_ && ind_y >= 0 && ind_y < planar_voxel_width_) {
        if (
          planar_voxel_dy_obs_[planar_voxel_width_ * ind_x + ind_y] < min_dy_obs_point_num_ ||
          !clear_dy_obs_) {
          float dis_z = point.z - planar_voxel_elev_[planar_voxel_width_ * ind_x + ind_y];
          if (consider_drop_) dis_z = fabs(dis_z);
          int planar_point_elev_size =
            planar_point_elev_[planar_voxel_width_ * ind_x + ind_y].size();
          if (
            dis_z >= 0 && dis_z < vehicle_height_ &&
            planar_point_elev_size >= min_block_point_num_) {
            terrain_cloud_elev_->push_back(point);
            terrain_cloud_elev_->points[terrain_cloud_elev_size].intensity = dis_z;

            terrain_cloud_elev_size++;
          }
        }
      }
    }
  }

  if (no_data_obstacle_ && no_data_inited_ == 2) {
    for (int i = 0; i < planar_voxel_num_; i++) {
      int planar_point_elev_size = planar_point_elev_[i].size();
      if (planar_point_elev_size < min_block_point_num_) {
        planar_voxel_edge_[i] = 1;
      }
    }

    for (int no_data_block_skip_count = 0; no_data_block_skip_count < no_data_block_skip_num_;
         no_data_block_skip_count++) {
      for (int i = 0; i < planar_voxel_num_; i++) {
        if (planar_voxel_edge_[i] >= 1) {
          int ind_x = static_cast<int>(i / planar_voxel_width_);
          int ind_y = i % planar_voxel_width_;
          bool edge_voxel = false;
          for (int d_x = -1; d_x <= 1; d_x++) {
            for (int d_y = -1; d_y <= 1; d_y++) {
              if (
                ind_x + d_x >= 0 && ind_x + d_x < planar_voxel_width_ && ind_y + d_y >= 0 &&
                ind_y + d_y < planar_voxel_width_) {
                if (
                  planar_voxel_edge_[planar_voxel_width_ * (ind_x + d_x) + ind_y + d_y] <
                  planar_voxel_edge_[i]) {
                  edge_voxel = true;
                }
              }
            }
          }

          if (!edge_voxel) planar_voxel_edge_[i]++;
        }
      }
    }

    for (int i = 0; i < planar_voxel_num_; i++) {
      if (planar_voxel_edge_[i] > no_data_block_skip_num_) {
        int ind_x = static_cast<int>(i / planar_voxel_width_);
        int ind_y = i % planar_voxel_width_;

        point.x =
          planar_voxel_size_ * (ind_x - planar_voxel_half_width_) + odom_.pose.pose.position.x;
        point.y =
          planar_voxel_size_ * (ind_y - planar_voxel_half_width_) + odom_.pose.pose.position.y;
        point.z = odom_.pose.pose.position.z;
        point.intensity = vehicle_height_;

        point.x -= planar_voxel_size_ / 4.0;
        point.y -= planar_voxel_size_ / 4.0;
        terrain_cloud_elev_->push_back(point);

        point.x += planar_voxel_size_ / 2.0;
        terrain_cloud_elev_->push_back(point);

        point.y += planar_voxel_size_ / 2.0;
        terrain_cloud_elev_->push_back(point);

        point.x -= planar_voxel_size_ / 2.0;
        terrain_cloud_elev_->push_back(point);
      }
    }
  }

  // ---- 视觉补盲点并入（方案 N3）----
  // 位置很关键：必须在 terrain_cloud_elev_ 填完（上面）之后、toROSMsg（下面）之前。
  // 此时 terrain_cloud_elev_ 是 odom 系，mergeVisionCloud() 把视觉点也变到 odom 系后并入，
  // 后面统一做 odom -> sensor_frame_ 的反变换，视觉点自动跟着走，不用重复实现坐标逻辑。
  // 同一处改动同时支撑出口 A（costmap）与出口 B（pointcloud_to_laserscan -> slam_toolbox）。
  mergeVisionCloud();

  clearing_cloud_ = false;

  // Publish points with elevation
  sensor_msgs::msg::PointCloud2 terrain_cloud;
  pcl::toROSMsg(*terrain_cloud_elev_, terrain_cloud);
  terrain_cloud.header.stamp = rclcpp::Time(static_cast<uint64_t>(laser_cloud_time_ * 1e9));
  terrain_cloud.header.frame_id = "odom";

  // Transform point cloud to lidar frame
  sensor_msgs::msg::PointCloud2 terrain_cloud_lidar;
  tf2::Transform tf_odom_to_lidar;
  tf2::fromMsg(odom_.pose.pose, tf_odom_to_lidar);
  pcl_ros::transformPointCloud(
    sensor_frame_, tf_odom_to_lidar.inverse(), terrain_cloud, terrain_cloud_lidar);

  // Publish the transformed point cloud
  terrain_map_pub_->publish(terrain_cloud_lidar);
}

// ---------------------------------------------------------------------------
// 视觉补盲（任务一，方案 N1~N3）
// ---------------------------------------------------------------------------

void TerrainAnalysisNode::visionCloudHandler(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  // 只保留最新一帧：雷达 20 Hz、视觉 10 Hz，攒旧帧没有意义
  std::lock_guard<std::mutex> lk(vision_mutex_);
  vision_msg_ = msg;
  ++vision_recv_count_;
}

bool TerrainAnalysisNode::updateVisionTransform()
{
  // 每帧重新取，而不是启动时查一次就缓存：
  // 实车模型 uic2025_sentry_robot 里 front_mid360 挂在 gimbal_yaw 下（静态边），
  // 但另一份模型 pb2025_sentry_robot 里它挂在 chassis 下 —— 那种情况下
  // T_lidar<-gimbal_yaw 会随云台 yaw 关节变化，缓存会让视觉点整体转错。
  // TF 查询在这个尺度下是微秒级，20 Hz 完全无压力，所以直接用最新值最安全。
  try {
    const auto tf_stamped = tf_buffer_->lookupTransform(
      sensor_frame_, vision_frame_, tf2::TimePointZero, tf2::durationFromSec(0.0));
    tf2::Transform base;
    tf2::fromMsg(tf_stamped.transform, base);

    // 补偿 gimbal_yaw 与视觉 yaw_axis 的固定偏差（默认全 0，见方案 Q1）
    tf2::Matrix3x3 R_off;
    R_off.setRPY(
      vision_yaw_offset_rpy_[0], vision_yaw_offset_rpy_[1], vision_yaw_offset_rpy_[2]);
    const tf2::Transform t_off(
      R_off, tf2::Vector3(
               vision_yaw_offset_xyz_[0], vision_yaw_offset_xyz_[1], vision_yaw_offset_xyz_[2]));
    tf_lidar_from_vision_ = base * t_off;

    if (!tf_ready_) {
      const auto origin = tf_lidar_from_vision_.getOrigin();
      RCLCPP_INFO(
        get_logger(), "视觉外参就绪: %s <- %s  平移(%.3f, %.3f, %.3f)", sensor_frame_.c_str(),
        vision_frame_.c_str(), origin.x(), origin.y(), origin.z());
    }
    tf_ready_ = true;
    return true;
  } catch (const tf2::TransformException & ex) {
    // 只在「从未成功过」时告警，并按 2 s 退避避免刷屏
    if (!tf_ready_) {
      const auto now_steady = std::chrono::steady_clock::now();
      if (now_steady >= vision_tf_next_try_) {
        vision_tf_next_try_ = now_steady + std::chrono::seconds(2);
        RCLCPP_WARN(
          get_logger(),
          "视觉外参查询失败 (%s -> %s): %s。确认 robot_state_publisher 已发布 gimbal_yaw",
          sensor_frame_.c_str(), vision_frame_.c_str(), ex.what());
      }
    }
    // 有缓存就继续用缓存，没有才算失败
    return tf_ready_;
  }
}

void TerrainAnalysisNode::mergeVisionCloud()
{
  if (!vision_cloud_enable_) return;
  if (odom_.header.frame_id.empty()) return;  // 还没收到 lidar_odometry

  sensor_msgs::msg::PointCloud2::ConstSharedPtr vmsg;
  size_t recv = 0;
  {
    std::lock_guard<std::mutex> lk(vision_mutex_);
    vmsg = vision_msg_;
    recv = vision_recv_count_;
  }
  if (!vmsg) return;

  // 新鲜度判据：header.stamp 是图像采集时刻（方案 §4.3），不是发布时刻
  const rclcpp::Time stamp(vmsg->header.stamp);
  const double age = (this->now() - stamp).seconds();
  if (age > vision_timeout_ || age < -vision_timeout_) {
    ++vision_skip_stale_;
    return;
  }

  if (!updateVisionTransform()) {
    ++vision_skip_tf_;
    return;
  }

  // T_odom<-gimbal_yaw = T_odom<-front_mid360 * T_front_mid360<-gimbal_yaw
  tf2::Transform tf_odom_to_lidar;
  tf2::fromMsg(odom_.pose.pose, tf_odom_to_lidar);
  const tf2::Transform tf_odom_to_vision = tf_odom_to_lidar * tf_lidar_from_vision_;

  sensor_msgs::msg::PointCloud2 v_in_odom;
  pcl_ros::transformPointCloud("odom", tf_odom_to_vision, *vmsg, v_in_odom);

  pcl::PointCloud<pcl::PointXYZI> raw;
  pcl::fromROSMsg(v_in_odom, raw);
  if (raw.empty()) return;

  pcl::PointCloud<pcl::PointXYZI>::Ptr raw_ptr =
    std::make_shared<pcl::PointCloud<pcl::PointXYZI>>(raw);
  pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>());
  vision_voxel_.setInputCloud(raw_ptr);
  vision_voxel_.filter(*filtered);

  const float ox = static_cast<float>(odom_.pose.pose.position.x);
  const float oy = static_cast<float>(odom_.pose.pose.position.y);
  const float max_r = static_cast<float>(vision_max_range_);
  const float intensity = static_cast<float>(vision_intensity_);

  size_t added = 0;
  for (auto & p : filtered->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    const float dx = p.x - ox;
    const float dy = p.y - oy;
    if (dx * dx + dy * dy > max_r * max_r) continue;
    // 必须覆盖 intensity：整条 map 点强度 = 离地高度(0~0.5)，
    // 而 IntensityObstacleLayer 只接受 (0.1, 2.0)，视觉点统一给 1.0 以便区分与保留
    p.intensity = intensity;
    terrain_cloud_elev_->push_back(p);
    ++added;
  }

  if (added > 0) ++vision_used_count_;

  // 每 100 帧打一次统计，联调时用来区分「没收到」还是「被过滤掉」
  if (++vision_log_tick_ % 100u == 0u) {
    RCLCPP_INFO(
      get_logger(), "视觉补盲: recv=%zu used=%zu skip_stale=%zu skip_tf=%zu 本帧=%zu/%zu", recv,
      vision_used_count_, vision_skip_stale_, vision_skip_tf_, added, filtered->size());
  }
}
}  // namespace terrain_analysis

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(terrain_analysis::TerrainAnalysisNode)
