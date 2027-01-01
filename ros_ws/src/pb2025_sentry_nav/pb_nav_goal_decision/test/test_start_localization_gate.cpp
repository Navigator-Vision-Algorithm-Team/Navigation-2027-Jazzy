#include <chrono>
#include <iostream>

#include "pb_nav_goal_decision/start_localization_gate.hpp"

using pb_nav_goal_decision::StartLocalizationGate;
using namespace std::chrono_literals;

int main()
{
  const auto t = StartLocalizationGate::Clock::time_point{} + 100s;
  StartLocalizationGate gate;
  int failures = 0;
  auto check = [&failures](bool result, const char * description) {
      if (!result) {
        std::cerr << description << '\n';
        ++failures;
      }
    };

  check(!gate.allows(t), "A new decision node must await its first heartbeat");
  gate.observe(true, t, 0s);
  check(gate.allows(t + 1900ms), "A fresh verification can release a pending start");
  check(!gate.allows(t + 2s), "A silent localizer cannot release a later match start");
  gate.observe(true, t + 3s, 1500ms);
  check(gate.allows(t + 3400ms), "A delayed sample only has its remaining lifetime");
  check(!gate.allows(t + 3500ms), "A queue delay cannot extend the verification");
  gate.observe(true, t + 4s, 2100ms);
  check(!gate.allows(t + 4s), "An expired sample must not grant a new lease");
  gate.observe(true, t + 4s, -10ms);
  check(!gate.allows(t + 4s), "A future timestamp must not extend the lease");
  gate.observe(true, t + 5s, 0s);
  gate.observe(false, t + 5100ms, 0s);
  check(!gate.allows(t + 5100ms), "A negative heartbeat revokes a pending start immediately");
  gate.observe(true, t + 6s, 0s);
  gate.firstGoalAccepted();
  gate.observe(false, t + 7s, 0s);
  check(gate.allows(t + 10s), "The startup gate must not interfere with an accepted match");
  StartLocalizationGate restarted;
  check(!restarted.allows(t + 10s), "A new run must not inherit a previous verification");
  return failures == 0 ? 0 : 1;
}
