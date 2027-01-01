// Copyright 2024 Polaris Xia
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

#include "pb_nav2_plugins/behaviors/back_up_free_space.hpp"


#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <utility>

namespace pb_nav2_behaviors
{
namespace
{
bool rayClear(
  const nav2_msgs::msg::Costmap & map, const geometry_msgs::msg::Pose2D & pose,
  double angle, double distance)
{
  const auto & md = map.metadata;
  if (md.resolution <= 0.0 || md.size_x == 0 || md.size_y == 0 ||
    map.data.size() != static_cast<size_t>(md.size_x) * md.size_y ||
    !std::isfinite(distance) || distance < 0.0)
  {
    return false;
  }
  const int steps = std::max(1, static_cast<int>(std::ceil(distance / (md.resolution * 0.5))));
  bool left_initial_inflation = false;
  for (int k = 0; k <= steps; ++k) {
    const double r = distance * k / steps;
    const int x = static_cast<int>(std::floor(
        (pose.x + r * std::cos(angle) - md.origin.position.x) / md.resolution));
    const int y = static_cast<int>(std::floor(
        (pose.y + r * std::sin(angle) - md.origin.position.y) / md.resolution));
    if (x < 0 || y < 0 || x >= static_cast<int>(md.size_x) || y >= static_cast<int>(md.size_y))
    {
      return false;
    }
    const auto cost = map.data[static_cast<size_t>(y) * md.size_x + x];
    if (cost >= 254 || (cost == 253 && left_initial_inflation)) {return false;}
    if (cost < 253) {left_initial_inflation = true;}
  }
  return left_initial_inflation;
}
}  // namespace

void BackUpFreeSpace::onConfigure()
{
  nav2_behaviors::DriveOnHeading<BackUpAction>::onConfigure();
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("Failed to lock behavior node");}
  nav2_util::declare_parameter_if_not_declared(node, "max_radius", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "service_name", rclcpp::ParameterValue("local_costmap/get_costmap"));
  nav2_util::declare_parameter_if_not_declared(node, "visualize", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, "recovery_base_frame", rclcpp::ParameterValue("chassis"));
  node->get_parameter("max_radius", max_radius_);
  node->get_parameter("service_name", service_name_);
  node->get_parameter("visualize", visualize_);
  node->get_parameter("recovery_base_frame", chassis_frame_);
  if (!std::isfinite(max_radius_) || max_radius_ <= 0.0) {
    throw std::invalid_argument("max_radius must be positive");
  }
  costmap_client_ = node->create_client<nav2_msgs::srv::GetCostmap>(service_name_);
  if (visualize_) {
    marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "back_up_free_space_markers", 1);
    marker_pub_->on_activate();
  }
}

void BackUpFreeSpace::onCleanup()
{
  costmap_client_.reset();
  marker_pub_.reset();
}

bool BackUpFreeSpace::fetchCostmap(nav2_msgs::msg::Costmap & map)
{
  if (!costmap_client_->service_is_ready()) {return false;}
  auto pending = costmap_client_->async_send_request(
    std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
  if (pending.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
    costmap_client_->remove_pending_request(pending);
    return false;
  }
  try {
    map = pending.get()->map;
    return !map.header.frame_id.empty() && map.metadata.resolution > 0.0 &&
           map.data.size() == static_cast<size_t>(map.metadata.size_x) * map.metadata.size_y;
  } catch (const std::exception & ex) {
    RCLCPP_WARN(logger_, "Retreat costmap unavailable: %s", ex.what());
    return false;
  }
}

nav2_behaviors::ResultStatus BackUpFreeSpace::onRun(
  const std::shared_ptr<const BackUpAction::Goal> command)
{
  stopRobot();
  if (!std::isfinite(command->target.x) || !std::isfinite(command->speed) ||
    std::abs(command->target.x) < 0.01 || std::abs(command->speed) < 0.01)
  {
    return {nav2_behaviors::Status::FAILED, BackUpAction::Result::INVALID_INPUT};
  }
  nav2_msgs::msg::Costmap map;
  if (!fetchCostmap(map)) {
    return {nav2_behaviors::Status::FAILED, BackUpAction::Result::UNKNOWN};
  }
  global_frame_ = map.header.frame_id;
  if (!nav2_util::getCurrentPose(
      initial_pose_, *tf_, global_frame_, chassis_frame_, transform_tolerance_))
  {
    return {nav2_behaviors::Status::FAILED, BackUpAction::Result::TF_ERROR};
  }
  geometry_msgs::msg::Pose2D pose;
  pose.x = initial_pose_.pose.position.x;
  pose.y = initial_pose_.pose.position.y;
  pose.theta = tf2::getYaw(initial_pose_.pose.orientation);
  command_x_ = std::min(std::abs(command->target.x), max_radius_);
  const float angle = findBestDirection(map, pose, -M_PI, M_PI, command_x_, M_PI / 32.0);
  if (!std::isfinite(angle)) {
    RCLCPP_WARN(logger_, "No free retreat sector; refusing a default forward command");
    return {nav2_behaviors::Status::FAILED, BackUpAction::Result::COLLISION_AHEAD};
  }
  const double speed = std::min(static_cast<double>(std::abs(command->speed)), 1.0);
  // 退让方向固定在代价地图里。每次发速度再换坐标，云台转动时也能沿原方向退。
  twist_x_ = std::cos(angle) * speed;
  twist_y_ = std::sin(angle) * speed;
  command_time_allowance_ = rclcpp::Duration(command->time_allowance);
  if (command_time_allowance_.seconds() <= 0.0) {
    command_time_allowance_ = rclcpp::Duration::from_seconds(3.0);
  }
  end_time_ = clock_->now() + command_time_allowance_;
  RCLCPP_WARN(logger_, "Retreat %.2f m at %.2f m/s toward free sector %.3f in %s",
    command_x_, speed, angle, global_frame_.c_str());
  return {nav2_behaviors::Status::SUCCEEDED, BackUpAction::Result::NONE};
}

geometry_msgs::msg::Twist BackUpFreeSpace::velocityInCommandFrame(double yaw) const
{
  geometry_msgs::msg::Twist command;
  command.linear.x = twist_x_ * std::cos(yaw) + twist_y_ * std::sin(yaw);
  command.linear.y = -twist_x_ * std::sin(yaw) + twist_y_ * std::cos(yaw);
  return command;
}

nav2_behaviors::ResultStatus BackUpFreeSpace::onCycleUpdate()
{
  if (clock_->now() >= end_time_) {
    stopRobot();
    return {nav2_behaviors::Status::FAILED, BackUpAction::Result::TIMEOUT};
  }
  geometry_msgs::msg::PoseStamped body, command_frame;
  if (!nav2_util::getCurrentPose(body, *tf_, global_frame_, chassis_frame_, transform_tolerance_) ||
    !nav2_util::getCurrentPose(
      command_frame, *tf_, global_frame_, robot_base_frame_, transform_tolerance_))
  {
    stopRobot();
    return {nav2_behaviors::Status::FAILED, BackUpAction::Result::TF_ERROR};
  }
  const double distance = std::hypot(body.pose.position.x - initial_pose_.pose.position.x,
    body.pose.position.y - initial_pose_.pose.position.y);
  feedback_->distance_traveled = distance;
  action_server_->publish_feedback(feedback_);
  if (distance >= command_x_) {
    stopRobot();
    return {nav2_behaviors::Status::SUCCEEDED, BackUpAction::Result::NONE};
  }
  geometry_msgs::msg::Pose2D pose;
  pose.x = body.pose.position.x;
  pose.y = body.pose.position.y;
  nav2_msgs::msg::Costmap map;
  // 只查还没走完的这段，途中出现新障碍就停下。
  if (!fetchCostmap(map) || map.header.frame_id != global_frame_ ||
    !rayClear(map, pose, std::atan2(twist_y_, twist_x_), command_x_ - distance))
  {
    stopRobot();
    RCLCPP_WARN(logger_, "Retreat centerline blocked or costmap unavailable");
    return {nav2_behaviors::Status::FAILED, BackUpAction::Result::COLLISION_AHEAD};
  }
  auto output = std::make_unique<geometry_msgs::msg::TwistStamped>();
  output->header.stamp = clock_->now();
  output->header.frame_id = robot_base_frame_;
  output->twist = velocityInCommandFrame(tf2::getYaw(command_frame.pose.orientation));
  vel_pub_->publish(std::move(output));
  return {nav2_behaviors::Status::RUNNING, BackUpAction::Result::NONE};
}

float BackUpFreeSpace::findBestDirection(
  const nav2_msgs::msg::Costmap & map, geometry_msgs::msg::Pose2D pose, float start_angle,
  float end_angle, float radius, float angle_increment)
{
  if (angle_increment <= 0.0 || end_angle <= start_angle || !std::isfinite(radius)) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  const int count = std::clamp(
    static_cast<int>(std::ceil((end_angle - start_angle) / angle_increment)), 4, 720);
  const double step = (end_angle - start_angle) / count;
  std::vector<bool> free(count);
  int free_count = 0;
  for (int i = 0; i < count; ++i) {
    free[i] = rayClear(map, pose, start_angle + i * step, radius);
    free_count += free[i];
  }
  const double preferred = std::remainder(pose.theta + M_PI, 2.0 * M_PI);
  if (free_count == count) {
    if (rayClear(map, pose, preferred, radius)) {return preferred;}
    const int index = (static_cast<int>(std::lround((preferred - start_angle) / step)) %
      count + count) % count;
    return std::remainder(start_angle + index * step, 2.0 * M_PI);
  }
  // 选最宽的空隙。两边一样宽时，优先往车尾方向退。
  int widest = 0;
  double best = std::numeric_limits<double>::quiet_NaN();
  double best_difference = std::numeric_limits<double>::infinity();
  for (int i = 0; i < count; ++i) {
    if (!free[i] || free[(i + count - 1) % count]) {continue;}
    int length = 0;
    while (length < count && free[(i + length) % count]) {++length;}
    const double angle = std::remainder(start_angle + (i + (length - 1) / 2) * step,
      2.0 * M_PI);
    const double difference = std::abs(std::remainder(angle - preferred, 2.0 * M_PI));
    if (length > widest || (length == widest && difference < best_difference)) {
      widest = length;
      best = angle;
      best_difference = difference;
    }
  }
  if (visualize_ && std::isfinite(best)) {visualize(pose, radius, best - step, best + step);}
  return best;
}

std::vector<geometry_msgs::msg::Point> BackUpFreeSpace::gatherFreePoints(
  const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float radius)
{
  std::vector<geometry_msgs::msg::Point> results;
  for (unsigned int i = 0; i < costmap.metadata.size_x; i++) {
    for (unsigned int j = 0; j < costmap.metadata.size_y; j++) {
      auto idx = i + j * costmap.metadata.size_x;
      auto x = i * costmap.metadata.resolution + costmap.metadata.origin.position.x;
      auto y = j * costmap.metadata.resolution + costmap.metadata.origin.position.y;
      if (std::hypot(x - pose.x, y - pose.y) <= radius && costmap.data[idx] == 0) {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        results.push_back(p);
      }
    }
  }
  return results;
}

void BackUpFreeSpace::visualize(
  geometry_msgs::msg::Pose2D pose, float radius, float first_safe_angle, float last_unsafe_angle)
{
  visualization_msgs::msg::MarkerArray markers;

  visualization_msgs::msg::Marker sector_marker;
  sector_marker.header.frame_id = global_frame_;
  sector_marker.header.stamp = clock_->now();
  sector_marker.ns = "direction";
  sector_marker.id = 0;
  sector_marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  sector_marker.action = visualization_msgs::msg::Marker::ADD;
  sector_marker.scale.x = 1.0;
  sector_marker.scale.y = 1.0;
  sector_marker.scale.z = 1.0;
  sector_marker.color.r = 0.0f;
  sector_marker.color.g = 1.0f;
  sector_marker.color.b = 0.0f;
  sector_marker.color.a = 0.2f;

  const float angle_step = 0.05f;
  for (float angle = first_safe_angle; angle <= last_unsafe_angle; angle += angle_step) {
    const float next_angle = std::min(angle + angle_step, last_unsafe_angle);

    geometry_msgs::msg::Point origin;
    origin.x = pose.x;
    origin.y = pose.y;
    origin.z = 0.0;

    geometry_msgs::msg::Point p1;
    p1.x = pose.x + radius * std::cos(angle);
    p1.y = pose.y + radius * std::sin(angle);
    p1.z = 0.0;

    geometry_msgs::msg::Point p2;
    p2.x = pose.x + radius * std::cos(next_angle);
    p2.y = pose.y + radius * std::sin(next_angle);
    p2.z = 0.0;

    sector_marker.points.push_back(origin);
    sector_marker.points.push_back(p1);
    sector_marker.points.push_back(p2);
  }
  markers.markers.push_back(sector_marker);

  auto create_arrow = [&](float angle, int id, float r, float g, float b) {
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = global_frame_;
    arrow.header.stamp = clock_->now();
    arrow.ns = "direction";
    arrow.id = id;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.scale.x = 0.05;
    arrow.scale.y = 0.1;
    arrow.scale.z = 0.1;
    arrow.color.r = r;
    arrow.color.g = g;
    arrow.color.b = b;
    arrow.color.a = 1.0;

    geometry_msgs::msg::Point start;
    start.x = pose.x;
    start.y = pose.y;
    start.z = 0.0;

    geometry_msgs::msg::Point end;
    end.x = start.x + radius * std::cos(angle);
    end.y = start.y + radius * std::sin(angle);
    end.z = 0.0;

    arrow.points.push_back(start);
    arrow.points.push_back(end);
    return arrow;
  };

  markers.markers.push_back(create_arrow(first_safe_angle, 1, 0.0f, 0.0f, 1.0f));
  markers.markers.push_back(create_arrow(last_unsafe_angle, 2, 0.0f, 0.0f, 1.0f));

  const float best_angle = (first_safe_angle + last_unsafe_angle) / 2.0f;
  markers.markers.push_back(create_arrow(best_angle, 3, 0.0f, 1.0f, 0.0f));

  marker_pub_->publish(markers);
}

}  // namespace pb_nav2_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pb_nav2_behaviors::BackUpFreeSpace, nav2_core::Behavior)
