#ifndef PB_NAV_GOAL_DECISION__START_LOCALIZATION_GATE_HPP_
#define PB_NAV_GOAL_DECISION__START_LOCALIZATION_GATE_HPP_

#include <chrono>

namespace pb_nav_goal_decision
{
class StartLocalizationGate
{
public:
  using Clock = std::chrono::steady_clock;

  void observe(bool verified, Clock::time_point now, std::chrono::nanoseconds sample_age)
  {
    // 从定位端发出时算起，消息在队列里等过的时间也算在这两秒内。
    const auto lifetime = std::chrono::seconds(2);
    if (verified && sample_age >= std::chrono::nanoseconds::zero() && sample_age < lifetime) {
      expires_at_ = now + std::chrono::duration_cast<Clock::duration>(lifetime - sample_age);
    } else {
      expires_at_ = Clock::time_point::min();
    }
  }

  bool allows(Clock::time_point now) const
  {
    // 只把关第一个自动目标。离开出生区后，返航也要能正常发点。
    return first_goal_accepted_ || now < expires_at_;
  }

  void firstGoalAccepted() { first_goal_accepted_ = true; }

private:
  Clock::time_point expires_at_ = Clock::time_point::min();
  bool first_goal_accepted_{false};
};
}  // namespace pb_nav_goal_decision

#endif  // PB_NAV_GOAL_DECISION__START_LOCALIZATION_GATE_HPP_
