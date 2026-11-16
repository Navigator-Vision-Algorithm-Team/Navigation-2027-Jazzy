// Copyright 2026 lkigai486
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

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "rcl/time.h"
#include "fake_vel_transform/fake_vel_transform.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace
{
using Twist = geometry_msgs::msg::Twist;
constexpr double HALF_PI = 1.5707963267948966;

class VelocityFrameTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void start(bool chassis = true, double spin = 0.0)
  {
    static unsigned int sequence = 0;
    const std::string ns = "/velocity_frame_test_" + std::to_string(++sequence);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=" + ns,
      "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"});
    options.parameter_overrides({
      {"robot_base_frame", "gimbal_yaw"}, {"fake_robot_base_frame", "gimbal_yaw_fake"},
      {"odom_topic", "odometry"}, {"input_cmd_vel_topic", "input"},
      {"output_cmd_vel_topic", "output"}, {"init_spin_speed", spin},
      {"use_chassis_velocity", chassis}, {"state_timeout", 0.3}});
    node_ = std::make_shared<fake_vel_transform::FakeVelTransform>(options);
    driver_ = std::make_shared<rclcpp::Node>("driver", options);
    input_ = driver_->create_publisher<Twist>("input", 10);
    odom_ = driver_->create_publisher<nav_msgs::msg::Odometry>("odometry", 10);
    path_ = driver_->create_publisher<nav_msgs::msg::Path>("local_plan", 10);
    joints_ = driver_->create_publisher<sensor_msgs::msg::JointState>(
      "serial/gimbal_joint_state", 10);
    output_ = driver_->create_subscription<Twist>("output", 10,
      [this](Twist::ConstSharedPtr msg) {received_.push_back(*msg);});
    broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(driver_);
    executor_.add_node(node_);
    executor_.add_node(driver_);
    ASSERT_TRUE(wait([this]() {
      return input_->get_subscription_count() > 0 && odom_->get_subscription_count() > 0 &&
             output_->get_publisher_count() > 0;
    }));
    pump(100);
  }

  void pump(int milliseconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
    do {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < end);
  }

  bool wait(const std::function<bool()> & ready)
  {
    for (int i = 0; i < 500; ++i) {
      executor_.spin_some();
      if (ready()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }

  void state(
    double q, bool feedback = true, bool tf = true, double age = 0.0,
    double chassis_yaw = 0.0)
  {
    stamp_ = node_->now() - rclcpp::Duration::from_seconds(0.02);
    if (feedback) {
      sensor_msgs::msg::JointState joint;
      joint.header.stamp = stamp_ - rclcpp::Duration::from_seconds(age);
      // Reversed order ensures the node finds yaw by name rather than array index.
      joint.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
      joint.position = {0.0, q};
      joints_->publish(joint);
    }
    if (tf) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = stamp_;
      transform.header.frame_id = "chassis";
      transform.child_frame_id = "gimbal_yaw";
      tf2::Quaternion rotation;
      rotation.setRPY(0, 0, q);
      transform.transform.rotation = tf2::toMsg(rotation);
      broadcaster_->sendTransform(transform);
    }
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp_;
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "gimbal_yaw";
    tf2::Quaternion rotation;
    rotation.setRPY(0, 0, q + chassis_yaw);
    odometry.pose.pose.orientation = tf2::toMsg(rotation);
    odom_->publish(odometry);
    pump(30);
  }

  Twist command(double x = 0.3, double y = 0.1, double wz = 0.0, bool sync = false)
  {
    received_.clear();
    if (sync) {
      nav_msgs::msg::Path path;
      path.header.stamp = stamp_;
      path.header.frame_id = "gimbal_yaw_fake";
      path_->publish(path);
      pump(10);
    }
    Twist input;
    input.linear.x = x;
    input.linear.y = y;
    input.angular.z = wz;
    input_->publish(input);
    pump(10);
    if (sync) {
      // ApproximateTime may wait for the following pair before committing a match.
      for (int i = 0; i < 3; ++i) {
        state(HALF_PI);
        nav_msgs::msg::Path path;
        path.header.stamp = stamp_;
        path.header.frame_id = "gimbal_yaw_fake";
        path_->publish(path);
        pump(5);
      }
    }
    EXPECT_TRUE(wait([this]() {return !received_.empty();}));
    return received_.empty() ? Twist{} : received_.back();
  }

  void expectVelocity(const Twist & value, double x, double y, double wz = 0.0)
  {
    EXPECT_NEAR(value.linear.x, x, 1e-6);
    EXPECT_NEAR(value.linear.y, y, 1e-6);
    EXPECT_NEAR(value.angular.z, wz, 1e-6);
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<fake_vel_transform::FakeVelTransform> node_;
  rclcpp::Node::SharedPtr driver_;
  rclcpp::Publisher<Twist>::SharedPtr input_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<Twist>::SharedPtr output_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  std::vector<Twist> received_;
};

TEST_F(VelocityFrameTest, DisabledPreservesGimbalVelocityAndSpinWithoutJointFeedback)
{
  start(false, 0.4);
  state(HALF_PI, false, false);
  expectVelocity(command(0.3, 0.1, 0.2), 0.1, -0.3, 0.6);
}

TEST_F(VelocityFrameTest, EnabledCancelsBothDirectionsOfGimbalRotation)
{
  start();
  for (double q : {0.0, HALF_PI, -HALF_PI}) {
    state(q);
    expectVelocity(command(), 0.3, 0.1);
  }
}

TEST_F(VelocityFrameTest, SynchronizedControllerCommandsAlsoUseChassisFrame)
{
  start();
  state(HALF_PI);
  expectVelocity(command(0.3, 0.1, 0.0, true), 0.3, 0.1);
}

TEST_F(VelocityFrameTest, ChassisHeadingStillRotatesTheWorldVelocity)
{
  start();
  state(-HALF_PI, true, true, 0.0, HALF_PI);
  expectVelocity(command(), 0.1, -0.3);
}

TEST_F(VelocityFrameTest, UsesJointTransformAtPoseTimeRatherThanNewestJointAngle)
{
  start();
  state(0.0);
  pump(10);
  const auto newer = driver_->now();
  sensor_msgs::msg::JointState joint;
  joint.header.stamp = newer;
  joint.name = {"gimbal_yaw_joint"};
  joint.position = {HALF_PI};
  joints_->publish(joint);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = newer;
  transform.header.frame_id = "chassis";
  transform.child_frame_id = "gimbal_yaw";
  tf2::Quaternion rotation;
  rotation.setRPY(0, 0, HALF_PI);
  transform.transform.rotation = tf2::toMsg(rotation);
  broadcaster_->sendTransform(transform);
  pump(20);
  expectVelocity(command(), 0.3, 0.1);
}

TEST_F(VelocityFrameTest, MissingRawFeedbackStopsEvenWhenTfExists)
{
  start();
  state(HALF_PI, false);
  expectVelocity(command(), 0.0, 0.0);
}

TEST_F(VelocityFrameTest, MissingTfStopsEvenWithFreshRawFeedback)
{
  start();
  state(HALF_PI, true, false);
  expectVelocity(command(), 0.0, 0.0);
}

TEST_F(VelocityFrameTest, AllowsBriefTfTransportDelayWithoutUsingWrongTimestamp)
{
  start();
  state(HALF_PI, true, false);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = stamp_;
  transform.header.frame_id = "chassis";
  transform.child_frame_id = "gimbal_yaw";
  tf2::Quaternion rotation;
  rotation.setRPY(0, 0, HALF_PI);
  transform.transform.rotation = tf2::toMsg(rotation);
  std::thread delayed([this, transform]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    broadcaster_->sendTransform(transform);
  });
  const auto output = command();
  delayed.join();
  expectVelocity(output, 0.3, 0.1);
}

TEST_F(VelocityFrameTest, InvalidOdometryStopsThroughWatchdogBeforeAnotherCommand)
{
  start();
  state(0.0);
  expectVelocity(command(), 0.3, 0.1);
  received_.clear();
  nav_msgs::msg::Odometry invalid;
  invalid.header.stamp = driver_->now();
  invalid.child_frame_id = "gimbal_yaw";
  // Explicitly zero w as well: ROS message defaults may initialize it to one.
  invalid.pose.pose.orientation.w = 0.0;
  odom_->publish(invalid);
  pump(60);
  ASSERT_FALSE(received_.empty());
  expectVelocity(received_.back(), 0.0, 0.0);
}

TEST_F(VelocityFrameTest, PausedRosClockDoesNotMakeTfWaitUnbounded)
{
  start();
  auto * clock = node_->get_clock()->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
  ASSERT_EQ(rcl_set_ros_time_override(clock, driver_->now().nanoseconds()), RCL_RET_OK);
  state(0.0, true, false);
  const auto begin = std::chrono::steady_clock::now();
  expectVelocity(command(), 0.0, 0.0);
  EXPECT_LT(std::chrono::steady_clock::now() - begin, std::chrono::milliseconds(200));
}

TEST_F(VelocityFrameTest, OldFeedbackWithNewTfDoesNotAuthorizeMotion)
{
  start();
  state(HALF_PI, true, true, 2.0);
  expectVelocity(command(), 0.0, 0.0);
}

TEST_F(VelocityFrameTest, WatchdogStopsWhenFeedbackAndCommandsCease)
{
  start();
  state(0.0);
  expectVelocity(command(), 0.3, 0.1);
  received_.clear();
  pump(400);
  ASSERT_FALSE(received_.empty());
  expectVelocity(received_.back(), 0.0, 0.0);
}

TEST_F(VelocityFrameTest, ZeroStopsWithoutPoseOrJointFeedbackEvenWithSpinEnabled)
{
  start(true, 0.4);
  expectVelocity(command(0.0, 0.0), 0.0, 0.0);
}

TEST_F(VelocityFrameTest, CannotChangeCoordinateContractWhileRunning)
{
  start();
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("use_chassis_velocity", false)).successful);
}
}  // namespace
