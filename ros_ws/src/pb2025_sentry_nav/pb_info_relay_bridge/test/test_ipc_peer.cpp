#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include "iox2/iceoryx2.hpp"
#include "msg/relay_msgs.hpp"

namespace wire = info_relay::msg;
constexpr auto ipc = iox2::ServiceType::Ipc;

template<typename T>
auto service(iox2::Node<ipc> & node, const std::string & name)
{
  auto ipc_name = iox2::ServiceName::create(name.c_str());
  return node.service_builder(ipc_name.value()).publish_subscribe<T>().create();
}

template<typename P, typename T>
void send(P & publisher, const T & data)
{
  auto loan = publisher.loan_uninit();
  if (!loan.has_value() || !iox2::send(std::move(loan.value().write_payload(data))).has_value()) {
    throw std::runtime_error("Test IPC publication failed");
  }
}

int main(int argc, char ** argv)
{
  if (argc < 3 || argc > 4) {
    return 1;
  }
  auto node = iox2::NodeBuilder().create<ipc>();
  const std::string prefix(argv[1]);
  const bool slow_imu = argc == 4 && std::string(argv[3]) == "slow_imu";
  auto health = service<wire::Health>(node.value(), prefix + "/health");
  auto game = service<wire::Game>(node.value(), prefix + "/game");
  auto robot = service<wire::Robot>(node.value(), prefix + "/robot");
  auto nav = service<wire::NavCmd>(node.value(), prefix + "/cmd_nav");
  auto imu = service<wire::Imu>(node.value(), prefix + "/imu");
  auto chassis = service<wire::Chassis>(node.value(), prefix + "/chassis");
  auto health_pub = health.value().publisher_builder().create();
  auto game_pub = game.value().publisher_builder().create();
  auto robot_pub = robot.value().publisher_builder().create();
  auto nav_sub = nav.value().subscriber_builder().create();
  auto imu_pub = imu.value().publisher_builder().create();
  auto chassis_pub = chassis.value().publisher_builder().create();
  std::cout << "IPC ready" << std::endl;
  for (std::uint64_t seq = 1; seq < 500; ++seq) {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    wire::Health h{};
    h.t_ns = h.last_rx_ns = stamp;
    h.seq = seq;
    h.transport_ok = 1;
    h.schema_version = static_cast<std::uint16_t>(std::stoi(argv[2]));
    send(health_pub.value(), h);
    wire::Game g{};
    g.t_ns = stamp;
    g.seq = seq;
    g.valid = 1;
    g.game_progress = 5;
    send(game_pub.value(), g);
    wire::Robot r{};
    r.t_ns = stamp;
    r.seq = seq;
    r.valid_mask = 1;
    r.current_hp = 0;
    r.maximum_hp = 100;
    send(robot_pub.value(), r);
    if (seq < 100) {
      // 让底盘和大 yaw 都跨过零度，再单独转小 yaw，检查雷达角度有没有被带跑。
      constexpr double turn = 6.283185307179586;
      const double chassis_world = 6.1 + 0.01 * seq;
      const double large_relative = seq < 50 ? 0.25 : -0.40;
      const double large_world = std::fmod(chassis_world + large_relative + turn, turn);
      const double small_world = std::fmod(large_world + 0.025 * seq, turn);
      wire::Imu i{};
      i.t_ns = stamp;
      i.seq = seq;
      i.gimbal_type = 2;
      i.yaw_rad = static_cast<float>(small_world);
      i.upper_yaw_rad = static_cast<float>(small_world - large_world);
      if (!slow_imu || seq % 3 == 1) {
        send(imu_pub.value(), i);
      }
      wire::Chassis c{};
      c.t_ns = stamp;
      c.seq = seq;
      c.chassis_enabled = seq < 80;
      c.feedback_angle = static_cast<float>(std::fmod(chassis_world, turn));
      send(chassis_pub.value(), c);
    }
    auto taken = nav_sub.value().receive();
    if (taken.has_value() && taken.value().has_value()) {
      const auto & cmd = taken.value().value().payload();
      if (cmd.source != 0 || cmd.t_ns == 0) {
        return 2;
      }
      if (cmd.vx == 0 && cmd.vy == 0 && cmd.wz == 0) {
        std::cout << "zero " << seq << std::endl;
      } else {
        std::cout << "velocity " << seq << ' ' << cmd.vx << ' ' << cmd.vy << ' ' << cmd.wz
                  << std::endl;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return 0;
}
