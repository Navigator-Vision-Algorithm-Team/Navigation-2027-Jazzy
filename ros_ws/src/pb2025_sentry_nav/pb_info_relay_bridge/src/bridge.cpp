#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include "geometry_msgs/msg/twist.hpp"
#include "iox2/iceoryx2.hpp"
#include "msg/relay_msgs.hpp"
#include "pb_info_relay_bridge/command_gate.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace pb_info_relay_bridge
{
namespace
{
namespace wire = info_relay::msg;
constexpr auto kIpc = iox2::ServiceType::Ipc;
template<typename Payload>
using Subscriber = iox2::Subscriber<kIpc, Payload, void>;

using NavPublisher = iox2::Publisher<kIpc, wire::NavCmd, void>;
static_assert(wire::kSchemaVersion == 3, "Review field semantics for a new IPC schema");

template<class Clock>
std::int64_t clockNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    Clock::now().time_since_epoch()).count();
}

bool freshWire(std::uint64_t stamp, std::int64_t now, std::int64_t timeout)
{
  return now > 0 && stamp <= static_cast<std::uint64_t>(now) &&
         fresh(static_cast<std::int64_t>(stamp), now, timeout);
}

// 一轮只处理时间最新的样本，避免把积压的角度逐帧重放。
template<typename Message>
std::optional<Message> receiveLatest(Subscriber<Message> & subscriber)
{
  std::optional<Message> latest;
  while (true) {
    auto sample = subscriber.receive();
    if (!sample.has_value() || !sample.value().has_value()) {
      return latest;
    }
    const auto & value = sample.value().value().payload();
    if (!latest || value.t_ns >= latest->t_ns) {
      latest = value;
    }
  }
}
}  // namespace

class Bridge : public rclcpp::Node
{
  template<typename Payload>
  auto open(iox2::Node<kIpc> & node, const char * topic)
  {
    auto name = iox2::ServiceName::create((prefix_ + "/" + topic).c_str());
    if (!name.has_value()) {
      throw std::invalid_argument("Invalid info_relay prefix: " + prefix_);
    }
    return node.service_builder(name.value()).publish_subscribe<Payload>().open();
  }

  template<typename Payload>
  std::optional<Subscriber<Payload>> subscribe(iox2::Node<kIpc> & node, const char * topic)
  {
    auto service = open<Payload>(node, topic);
    if (service.has_value()) {
      auto port = service.value().subscriber_builder().create();
      if (port.has_value()) {
        return std::move(port.value());
      }
    }
    return {};
  }

public:
  Bridge()
  : Node("info_relay_bridge"),
    prefix_(declare_parameter<std::string>("relay_prefix", wire::kDefaultPrefix)),
    enable_motion_(declare_parameter("enable_motion", false)),
    read_gimbal_from_info_relay_(declare_parameter("read_gimbal_from_info_relay", true)),
    yaw_zero_offset_rad_(declare_parameter("yaw_zero_offset_rad", 0.0)),
    gate_(kCommandTimeout)
  {
    if (!std::isfinite(yaw_zero_offset_rad_)) {
      throw std::invalid_argument("yaw_zero_offset_rad must be finite");
    }
    ready_pub_ = create_publisher<std_msgs::msg::Bool>("info_relay/transport_ready", 1);
    game_pub_ = create_publisher<std_msgs::msg::UInt8>("info_relay/referee/game_progress", 1);
    hp_pub_ = create_publisher<std_msgs::msg::Int32>("info_relay/referee/current_hp", 1);
    max_hp_pub_ = create_publisher<std_msgs::msg::Int32>("info_relay/referee/maximum_hp", 1);
    if (read_gimbal_from_info_relay_) {
      yaw_pub_ = create_publisher<sensor_msgs::msg::JointState>("info_relay/gimbal_joint_state", 1);
    }
    if (enable_motion_) {
      motion_ready_pub_ = create_publisher<std_msgs::msg::Bool>("info_relay/motion_ready", 1);
      if (!read_gimbal_from_info_relay_) {
        joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
          "serial/gimbal_joint_state", rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::JointState::ConstSharedPtr message) { onJoints(*message); });
      }
      twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(1).reliable().durability_volatile(),
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
          const auto wall_now = clockNs<std::chrono::system_clock>();
          const auto source_time = info.get_rmw_message_info().source_timestamp;
          const auto steady_now = clockNs<std::chrono::steady_clock>();
          // DDS 用系统时间。扣掉排队耗时后，再换到 IPC 的单调时钟。
          if (fresh(source_time, wall_now, kCommandTimeout)) {
            command_stamp_ = steady_now - (wall_now - source_time);
            command_ = Velocity{msg->linear.x, msg->linear.y, msg->angular.z};
          }
        });
    }
  }

  int run()
  {
    auto node = iox2::NodeBuilder().create<kIpc>();
    if (!node.has_value()) {
      throw std::runtime_error("Cannot create iceoryx2 IPC node");
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    while (rclcpp::ok()) {
      auto health = subscribe<wire::Health>(node.value(), wire::kTopicHealth);
      auto game = subscribe<wire::Game>(node.value(), wire::kTopicGame);
      auto robot = subscribe<wire::Robot>(node.value(), wire::kTopicRobot);
      auto imu = read_gimbal_from_info_relay_ ?
        subscribe<wire::Imu>(node.value(), wire::kTopicImu) : std::nullopt;
      auto chassis = read_gimbal_from_info_relay_ ?
        subscribe<wire::Chassis>(node.value(), wire::kTopicChassis) : std::nullopt;
      if (health && game && robot && (!read_gimbal_from_info_relay_ || (imu && chassis))) {
        const auto imu_sub = imu ? &*imu : nullptr;
        const auto chassis_sub = chassis ? &*chassis : nullptr;
        if (enable_motion_) {
          auto nav = open<wire::NavCmd>(node.value(), wire::kTopicCmdNav);
          if (nav.has_value()) {
            auto nav_pub = nav.value().publisher_builder().create();
            if (nav_pub.has_value()) {
              poll(executor, *health, *game, *robot, &nav_pub.value(), imu_sub, chassis_sub);
            }
          }
        } else {
          poll(executor, *health, *game, *robot, nullptr, imu_sub, chassis_sub);
        }
      }
      gate_.setReady(false, clockNs<std::chrono::steady_clock>());
      command_.reset();
      publishReady(false, false);
      if (rclcpp::ok()) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for IPC services / Health");
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
    }
    return 0;
  }

private:
  static constexpr std::int64_t kHealthTimeout = 350'000'000;
  static constexpr std::int64_t kCommandTimeout = 200'000'000;
  static constexpr std::int64_t kJointTimeout = 300'000'000;
  static constexpr std::int64_t kFeedbackMaxAge = 100'000'000;
  static constexpr std::uint64_t kFeedbackMaxSkew = 15'000'000;

  void poll(rclcpp::executors::SingleThreadedExecutor & executor,
    Subscriber<wire::Health> & health_sub, Subscriber<wire::Game> & game_sub,
    Subscriber<wire::Robot> & robot_sub, NavPublisher * nav_pub,
    Subscriber<wire::Imu> * imu_sub, Subscriber<wire::Chassis> * chassis_sub)
  {
    std::optional<wire::Health> previous;
    std::optional<wire::Imu> imu;
    std::optional<wire::Chassis> chassis;
    std::uint64_t last_yaw_stamp = 0;
    const auto connected_at = clockNs<std::chrono::steady_clock>();
    auto next_status = connected_at;
    bool compatible = false;
    while (rclcpp::ok()) {
      executor.spin_some();
      const auto health = receiveLatest(health_sub);
      const auto game = receiveLatest(game_sub);
      const auto robot = receiveLatest(robot_sub);
      const auto now = clockNs<std::chrono::steady_clock>();
      if (health && (!previous || health->t_ns > previous->t_ns)) {
        if (previous && (health->seq <= previous->seq || !health->transport_ok)) {
          gate_.setReady(false, now);
          imu.reset();
          chassis.reset();
          last_yaw_stamp = 0;
        }
        previous = health;
        compatible = health->schema_version == wire::kSchemaVersion;
        if (!compatible) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
            "info_relay schema %u, expected %u", health->schema_version, wire::kSchemaVersion);
        }
      }
      const bool transport_ready = compatible && freshWire(previous->t_ns, now, kHealthTimeout) &&
        previous->transport_ok && freshWire(previous->last_rx_ns, now, kHealthTimeout);
      if (transport_ready) {
        publishRefereeDiagnostics(game, robot, now);
      }
      if (imu_sub && chassis_sub) {
        const auto imu_new = receiveLatest(*imu_sub);
        const auto chassis_new = receiveLatest(*chassis_sub);
        if (!transport_ready) {
          imu.reset();
          chassis.reset();
          last_yaw_stamp = 0;
        } else {
          if (imu_new && (!imu || imu_new->t_ns > imu->t_ns)) {
            imu = imu_new;
          }
          if (chassis_new && (!chassis || chassis_new->t_ns > chassis->t_ns)) {
            chassis = chassis_new;
          }
          if (imu && chassis) {
            publishLidarYaw(*imu, *chassis, last_yaw_stamp);
          }
        }
      }

      // 底盘和 IMU 更新不同步。等下一对数据时，上次配对的角度最多用 100 ms。
      const bool feedback_ready = read_gimbal_from_info_relay_ ?
        (imu && chassis && chassis->chassis_enabled == 1 &&
        freshYawSamples(*imu, *chassis, now) && freshWire(last_yaw_stamp, now, kFeedbackMaxAge)) :
        fresh(joint_stamp_, get_clock()->now().nanoseconds(), kJointTimeout);
      const bool motion_ready = nav_pub && transport_ready && feedback_ready;
      if (now >= next_status) {
        publishReady(transport_ready, motion_ready);
        next_status = now + 100'000'000;
      }
      gate_.setReady(motion_ready, now);
      gate_.expire(now);
      if (nav_pub && compatible) {
        forwardCommand(*nav_pub, now);
      }
      command_.reset();
      if (now - connected_at > kHealthTimeout &&
        (!previous || !freshWire(previous->t_ns, now, kHealthTimeout)))
      {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (nav_pub && compatible) {
      sendCommand(*nav_pub, {}, clockNs<std::chrono::steady_clock>());
    }
  }

  static bool freshYawSamples(const wire::Imu & imu, const wire::Chassis & chassis,
    std::int64_t now)
  {
    return imu.gimbal_type == 2 &&
           freshWire(imu.t_ns, now, kFeedbackMaxAge) &&
           freshWire(chassis.t_ns, now, kFeedbackMaxAge) &&
           std::isfinite(imu.yaw_rad) && std::isfinite(imu.upper_yaw_rad) &&
           std::isfinite(chassis.feedback_angle);
  }

  void publishLidarYaw(const wire::Imu & imu, const wire::Chassis & chassis,
    std::uint64_t & previous_stamp)
  {
    const auto now = clockNs<std::chrono::steady_clock>();
    const auto stamp = std::min(imu.t_ns, chassis.t_ns);
    const auto skew = std::max(imu.t_ns, chassis.t_ns) - stamp;
    if (stamp <= previous_stamp || skew > kFeedbackMaxSkew || !freshYawSamples(imu, chassis, now)) {
      return;
    }

    // 雷达跟着大 yaw 转。先扣掉小 yaw 的相对角，再减底盘航向。
    constexpr double turn = 6.283185307179586;
    const double lower_world = static_cast<double>(imu.yaw_rad) - imu.upper_yaw_rad;
    const double yaw = std::remainder(
      lower_world - chassis.feedback_angle - yaw_zero_offset_rad_, turn);
    sensor_msgs::msg::JointState message;
    message.header.stamp = get_clock()->now() -
      rclcpp::Duration::from_nanoseconds(now - static_cast<std::int64_t>(stamp));
    message.name.emplace_back("gimbal_yaw_joint");
    message.position.push_back(yaw);
    yaw_pub_->publish(message);
    previous_stamp = stamp;
  }

  void forwardCommand(NavPublisher & publisher, std::int64_t now)
  {
    // 零速没发出去就等下一轮，避免重连时直接沿用旧速度。
    if (gate_.requiresStop()) {
      if (!sendCommand(publisher, {}, now)) {
        return;
      }
      gate_.onStopSent();
    }
    if (!command_) {
      return;
    }
    const auto accepted = gate_.accept(*command_, command_stamp_, now);
    if (!accepted) {
      return;
    }
    if (sendCommand(publisher, *accepted, command_stamp_)) {
      gate_.onCommandSent(*accepted);
    } else {
      gate_.setReady(false, now);
    }
  }

  bool sendCommand(NavPublisher & publisher, Velocity velocity, std::int64_t stamp)
  {
    wire::NavCmd message{};
    message.t_ns = static_cast<std::uint64_t>(stamp);
    message.vx = static_cast<float>(velocity.vx);
    message.vy = static_cast<float>(velocity.vy);  // ROS 左为正，串口封包时由 relay 翻一次符号。
    message.wz = static_cast<float>(velocity.wz);
    message.source = 0;
    auto loan = publisher.loan_uninit();
    if (!loan.has_value()) {
      return false;
    }
    auto sent = iox2::send(std::move(loan.value().write_payload(message)));
    if (!sent.has_value() || sent.value() == 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Failed to publish cmd_nav to IPC");
      return false;
    }
    return true;
  }

  void onJoints(const sensor_msgs::msg::JointState & message)
  {
    const auto yaw = std::find(message.name.begin(), message.name.end(), "gimbal_yaw_joint");
    if (yaw == message.name.end() || message.name.size() != message.position.size() ||
      !std::isfinite(message.position[std::distance(message.name.begin(), yaw)]))
    {
      joint_stamp_ = 0;
      return;
    }
    const auto stamp = rclcpp::Time(message.header.stamp).nanoseconds();
    if (fresh(stamp, get_clock()->now().nanoseconds(), kJointTimeout) && stamp > joint_stamp_) {
      joint_stamp_ = stamp;
    }
  }

  void publishReady(bool ready, bool motion_ready)
  {
    std_msgs::msg::Bool msg;
    msg.data = ready;
    ready_pub_->publish(msg);
    if (motion_ready_pub_) {
      msg.data = motion_ready;
      motion_ready_pub_->publish(msg);
    }
  }

  void publishRefereeDiagnostics(const std::optional<wire::Game> & game,
    const std::optional<wire::Robot> & robot, std::int64_t now)
  {
    // v3 的时间戳只说明缓存何时发出，裁判数据先供联调查看。
    if (game && game->valid && game->game_progress <= 5 &&
      freshWire(game->t_ns, now, kHealthTimeout))
    {
      std_msgs::msg::UInt8 msg;
      msg.data = game->game_progress;
      game_pub_->publish(msg);
    }
    if (robot && (robot->valid_mask & 0x01) && robot->maximum_hp > 0 &&
      robot->current_hp <= robot->maximum_hp && freshWire(robot->t_ns, now, kHealthTimeout))
    {
      std_msgs::msg::Int32 msg;
      msg.data = robot->current_hp;
      hp_pub_->publish(msg);
      msg.data = robot->maximum_hp;
      max_hp_pub_->publish(msg);
    }
  }

  std::string prefix_;
  bool enable_motion_;
  bool read_gimbal_from_info_relay_;
  double yaw_zero_offset_rad_;
  CommandGate gate_;
  std::int64_t joint_stamp_{0};
  std::int64_t command_stamp_{0};
  std::optional<Velocity> command_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr motion_ready_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr game_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr hp_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr max_hp_pub_;
};
}  // namespace pb_info_relay_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 1;
  try {
    result = std::make_shared<pb_info_relay_bridge::Bridge>()->run();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("info_relay_bridge"), "%s", error.what());
  }
  rclcpp::shutdown();
  return result;
}
