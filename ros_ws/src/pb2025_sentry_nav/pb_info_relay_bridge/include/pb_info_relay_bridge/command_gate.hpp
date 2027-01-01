#ifndef PB_INFO_RELAY_BRIDGE__COMMAND_GATE_HPP_
#define PB_INFO_RELAY_BRIDGE__COMMAND_GATE_HPP_

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace pb_info_relay_bridge
{
struct Velocity
{
  double vx;
  double vy;
  double wz;
};

inline bool fresh(std::int64_t stamp, std::int64_t now, std::int64_t max_age)
{
  return stamp > 0 && stamp <= now && now - stamp <= max_age;
}

class CommandGate
{
public:
  explicit CommandGate(std::int64_t timeout_ns) : timeout_ns_(timeout_ns) {}

  void setReady(bool ready, std::int64_t now)
  {
    // 掉线和重连都先发零速。恢复后只收这次就绪之后发出的指令。
    if (ready_ != ready) {
      ready_ = ready;
      ready_since_ = now;
      stop_required_ = true;
      moving_ = false;
    }
  }

  std::optional<Velocity> accept(Velocity velocity, std::int64_t stamp, std::int64_t now)
  {
    if (!ready_ || stop_required_ || stamp <= ready_since_ || stamp <= last_command_ ||
      !fresh(stamp, now, timeout_ns_))
    {
      return {};
    }
    last_command_ = stamp;
    if (!fitsFloat(velocity.vx) || !fitsFloat(velocity.vy) || !fitsFloat(velocity.wz)) {
      stop_required_ = true;
      return {};
    }
    return velocity;
  }

  void onCommandSent(Velocity velocity)
  {
    moving_ = velocity.vx != 0.0 || velocity.vy != 0.0 || velocity.wz != 0.0;
  }

  void expire(std::int64_t now)
  {
    if (moving_ && !fresh(last_command_, now, timeout_ns_)) {
      stop_required_ = true;
    }
  }

  bool requiresStop() const { return stop_required_; }
  void onStopSent()
  {
    stop_required_ = false;
    moving_ = false;
  }

private:
  static bool fitsFloat(double value)
  {
    // 速度上限由导航 YAML 决定，这里只检查 IPC 的 float 字段能否表示。
    return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
  }

  std::int64_t timeout_ns_;
  std::int64_t last_command_{0};
  std::int64_t ready_since_{0};
  bool ready_{false};
  bool moving_{false};
  bool stop_required_{true};
};
}  // namespace pb_info_relay_bridge

#endif  // PB_INFO_RELAY_BRIDGE__COMMAND_GATE_HPP_
