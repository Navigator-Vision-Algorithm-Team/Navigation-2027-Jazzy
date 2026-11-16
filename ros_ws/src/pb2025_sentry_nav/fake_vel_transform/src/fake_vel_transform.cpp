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

#include "fake_vel_transform/fake_vel_transform.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{

constexpr double EPSILON = 1e-5;
constexpr double CONTROLLER_TIMEOUT = 0.5;

namespace
{
bool validOrientation(const geometry_msgs::msg::Quaternion & q)
{
  const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(norm_squared) && norm_squared > EPSILON * EPSILON;
}
}  // namespace

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "gimbal_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("local_plan_topic", "local_plan");
  this->declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "");
  this->declare_parameter<float>("init_spin_speed", 0.0);

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("local_plan_topic", local_plan_topic_);
  this->get_parameter("cmd_spin_topic", cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("init_spin_speed", spin_speed_);

  // Coordinate contracts are selected at startup, never changed during motion.
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  use_chassis_velocity_ = this->declare_parameter<bool>(
    "use_chassis_velocity", false, startup_only);
  chassis_frame_ = this->declare_parameter<std::string>("chassis_frame", "chassis", startup_only);
  const auto joint_topic = this->declare_parameter<std::string>(
    "gimbal_joint_state_topic", "serial/gimbal_joint_state", startup_only);
  state_timeout_ = this->declare_parameter<double>("state_timeout", 0.3, startup_only);
  if (!std::isfinite(state_timeout_) || state_timeout_ <= 0.0 || chassis_frame_.empty()) {
    throw std::invalid_argument("state_timeout must be positive and chassis_frame must be set");
  }

  if (use_chassis_velocity_) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    // A separate TF receiver can fill the buffer during the bounded lookup wait.
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_topic, rclcpp::SensorDataQoS(),
      std::bind(&FakeVelTransform::jointStateCallback, this, std::placeholders::_1));
  }
  RCLCPP_INFO(
    get_logger(), "Velocity output frame: %s (use_chassis_velocity=%s)",
    use_chassis_velocity_ ? chassis_frame_.c_str() : robot_base_frame_.c_str(),
    use_chassis_velocity_ ? "true" : "false");

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_chassis_pub_ =
    this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);

  cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
    cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 10,
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));

  odom_sub_filter_.subscribe(this, odom_topic_);
  local_plan_sub_filter_.subscribe(this, local_plan_topic_);
  odom_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
  local_plan_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));

  // Twist has no header. Pair the stamped local plan with odometry to obtain
  // the heading used to rotate the controller command.
  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(100), odom_sub_filter_, local_plan_sub_filter_);
  sync_->registerCallback(
    std::bind(&FakeVelTransform::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

  // 50Hz Timer to send transform from `robot_base_frame` to `fake_robot_base_frame`
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&FakeVelTransform::publishTransform, this));
}

void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  if (!std::isfinite(msg->data)) {
    return;
  }
  spin_speed_ = msg->data;
}

void FakeVelTransform::jointStateCallback(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const auto yaw = std::find(msg->name.begin(), msg->name.end(), "gimbal_yaw_joint");
  if (yaw == msg->name.end() || msg->position.size() != msg->name.size() ||
    !std::isfinite(msg->position[std::distance(msg->name.begin(), yaw)]))
  {
    last_joint_state_.reset();
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
  if (!isFresh(stamp)) {
    last_joint_state_.reset();
    return;
  }
  if (last_joint_state_ && stamp <= rclcpp::Time(
      last_joint_state_->header.stamp, get_clock()->get_clock_type()))
  {
    return;  // Duplicate or out-of-order feedback cannot extend its lifetime.
  }
  last_joint_state_ = msg;
  last_joint_receive_time_ = now();
}

void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  if (!validOrientation(msg->pose.pose.orientation)) {
    current_odometry_ = msg;
    return;  // Invalidate motion without broadcasting an invalid fake-frame rotation.
  }
  // NOTE: Haven't synced with local_plan
  if ((rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    current_robot_base_angle_ = tf2::getYaw(msg->pose.pose.orientation);
    current_odometry_ = msg;
  }
}

void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  last_cmd_receive_time_ = now();
  const bool is_zero_vel = std::abs(msg->linear.x) < EPSILON && std::abs(msg->linear.y) < EPSILON &&
                           std::abs(msg->angular.z) < EPSILON;
  if (
    is_zero_vel ||
    (rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    // If received velocity cannot be synchronized, publish it directly
    latest_cmd_vel_.reset();
    publishVelocity(msg);
  } else {
    latest_cmd_vel_ = msg;
  }
}

void FakeVelTransform::localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & /*msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  // Consider nav2_controller_server is activated when receiving local_plan
  last_controller_activate_time_ = rclcpp::Clock().now();
}

void FakeVelTransform::syncCallback(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg,
  const nav_msgs::msg::Path::ConstSharedPtr & /*local_plan_msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  geometry_msgs::msg::Twist::SharedPtr current_cmd_vel;
  {
    if (!latest_cmd_vel_) {
      return;
    }
    current_cmd_vel = latest_cmd_vel_;
    latest_cmd_vel_.reset();
  }

  current_odometry_ = odom_msg;
  if (validOrientation(odom_msg->pose.pose.orientation)) {
    current_robot_base_angle_ = tf2::getYaw(odom_msg->pose.pose.orientation);
  }
  publishVelocity(current_cmd_vel);
}

void FakeVelTransform::publishTransform()
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  if (use_chassis_velocity_ && velocity_active_ && !hasFreshState()) {
    cmd_vel_chassis_pub_->publish(geometry_msgs::msg::Twist{});
    latest_cmd_vel_.reset();
    velocity_active_ = false;
    RCLCPP_WARN(get_logger(), "Chassis velocity stopped: command or state feedback expired");
  }
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->get_clock()->now();
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id = fake_robot_base_frame_;
  tf2::Quaternion q;
  q.setRPY(0, 0, -current_robot_base_angle_);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

bool FakeVelTransform::isFresh(const rclcpp::Time & stamp) const
{
  const double age = (now() - stamp).seconds();
  return stamp.nanoseconds() > 0 && age >= 0.0 && age <= state_timeout_;
}

bool FakeVelTransform::hasFreshState() const
{
  return current_odometry_ && last_joint_state_ &&
         validOrientation(current_odometry_->pose.pose.orientation) &&
         current_odometry_->child_frame_id == robot_base_frame_ &&
         isFresh(rclcpp::Time(current_odometry_->header.stamp, get_clock()->get_clock_type())) &&
         isFresh(rclcpp::Time(last_joint_state_->header.stamp, get_clock()->get_clock_type())) &&
         isFresh(last_joint_receive_time_) && isFresh(last_cmd_receive_time_);
}

void FakeVelTransform::publishVelocity(const geometry_msgs::msg::Twist::SharedPtr & twist)
{
  geometry_msgs::msg::Twist out;
  const bool finite = std::isfinite(twist->linear.x) && std::isfinite(twist->linear.y) &&
    std::isfinite(twist->angular.z) && std::isfinite(current_robot_base_angle_) &&
    (!current_odometry_ || validOrientation(current_odometry_->pose.pose.orientation));
  const bool zero = std::abs(twist->linear.x) < EPSILON &&
    std::abs(twist->linear.y) < EPSILON && std::abs(twist->angular.z) < EPSILON;
  double output_angle = current_robot_base_angle_;
  bool valid = finite;
  if (use_chassis_velocity_ && finite && !zero) {
    valid = hasFreshState();
    if (valid) {
      try {
        // Match joint yaw to the lidar pose timestamp, never mix old pose and latest yaw.
        const rclcpp::Time stamp(
          current_odometry_->header.stamp, get_clock()->get_clock_type());
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
        // Bound waiting with wall time even when a simulation /clock is paused.
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline &&
          !tf_buffer_->canTransform(
            chassis_frame_, robot_base_frame_, stamp, rclcpp::Duration::from_seconds(0.0)))
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const auto relative = tf_buffer_->lookupTransform(
          chassis_frame_, robot_base_frame_, stamp, rclcpp::Duration::from_seconds(0.0));
        output_angle -= tf2::getYaw(relative.transform.rotation);
        valid = std::isfinite(output_angle) && hasFreshState();
      } catch (const tf2::TransformException & ex) {
        valid = false;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Chassis TF unavailable: %s", ex.what());
      }
    }
    if (!valid) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Chassis velocity blocked: fresh joint/odometry/TF required");
    }
  }
  if (valid && !zero) {
    // Planar rotation: chassis and gimbal_yaw share an XY control point in this model.
    // angular.z remains a chassis rotation demand, independent of joint speed.
    out = transformVelocity(twist, output_angle);
  }
  velocity_active_ = valid && !zero;
  cmd_vel_chassis_pub_->publish(out);
}

geometry_msgs::msg::Twist FakeVelTransform::transformVelocity(
  const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff)
{
  geometry_msgs::msg::Twist aft_tf_vel;
  const bool is_translating = std::hypot(twist->linear.x, twist->linear.y) >= EPSILON;
  aft_tf_vel.angular.z = twist->angular.z + (is_translating ? spin_speed_ : 0.0);
  aft_tf_vel.linear.x = twist->linear.x * cos(yaw_diff) + twist->linear.y * sin(yaw_diff);
  aft_tf_vel.linear.y = -twist->linear.x * sin(yaw_diff) + twist->linear.y * cos(yaw_diff);
  return aft_tf_vel;
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
