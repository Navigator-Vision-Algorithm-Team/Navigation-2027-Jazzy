#include <cstdlib>
#include <iostream>
#include <limits>

#include "pb_info_relay_bridge/command_gate.hpp"

using pb_info_relay_bridge::CommandGate;
using pb_info_relay_bridge::Velocity;

void expect(bool condition, const char * failure)
{
  if (!condition) {
    std::cerr << failure << '\n';
    std::exit(EXIT_FAILURE);
  }
}

int main()
{
  // 取一组超过旧桥接限值的速度，三轴都应按原值通过。
  const Velocity right{0.3, -0.4, 1.0};
  CommandGate gate(20);
  expect(!gate.accept(right, 99, 100), "accepted motion before the relay was ready");
  expect(gate.requiresStop(), "connection must start with a zero");
  gate.setReady(true, 100);
  expect(!gate.accept(right, 100, 100), "accepted motion before the initial zero");
  gate.onStopSent();
  expect(!gate.accept(right, 99, 101), "replayed a command from before the connection");
  const auto command = gate.accept(right, 101, 102);
  expect(command && command->vx == right.vx && command->vy == right.vy && command->wz == right.wz,
    "bridge changed the speed or axis signs");
  gate.onCommandSent(*command);
  gate.expire(121);
  expect(!gate.requiresStop(), "expired an exactly-on-time command");
  gate.expire(122);
  expect(gate.requiresStop(), "failed to stop after command expiry");
  gate.onStopSent();
  expect(!gate.accept(right, 101, 122), "revived the expired command");
  expect(!gate.accept(right, 124, 123), "accepted a command from the future");
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  expect(!gate.accept({nan, 0, 0}, 122, 123), "accepted an invalid command");
  expect(gate.requiresStop(), "invalid command did not require a zero");
  gate.onStopSent();
  const auto next = gate.accept(right, 124, 125);
  expect(next.has_value(), "did not recover on a new command");
  gate.onCommandSent(*next);
  gate.setReady(false, 126);
  expect(gate.requiresStop() && !gate.accept(right, 127, 127),
    "link loss did not block commands immediately");
  gate.setReady(true, 128);
  gate.onStopSent();
  expect(!gate.accept(right, 127, 129), "replayed a command received during link loss");
  expect(gate.accept(right, 129, 130).has_value(), "fresh command after reconnection was blocked");
  expect(!gate.accept({1e99, 0, 0}, 130, 131), "accepted a value outside float range");
  std::cout << "PASS: chassis axes, startup zero, command expiry and reconnect\n";
}
