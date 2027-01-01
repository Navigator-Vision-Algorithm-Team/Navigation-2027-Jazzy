#ifndef PB_NAV_GOAL_DECISION__GOAL_DECISION_NODE_HPP_
#define PB_NAV_GOAL_DECISION__GOAL_DECISION_NODE_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "pb_nav_goal_decision/start_localization_gate.hpp"

#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace pb_nav_goal_decision
{

struct GoalPoint
{
  std::string frame_id;
  double x;
  double y;
  double yaw;  // 弧度
};

class GoalDecisionNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit GoalDecisionNode(const rclcpp::NodeOptions & options);

private:
  void loadConfig(const std::string & filepath);
  NavigateToPose::Goal buildGoalMsg(const std::string & point_name);

  // 裁判数据
  void gameProgressCallback(const std_msgs::msg::UInt8::ConstSharedPtr msg);
  void currentHpCallback(const std_msgs::msg::Int32::ConstSharedPtr msg);
  void maximumHpCallback(const std_msgs::msg::Int32::ConstSharedPtr msg);
  void recomputeHpLow();

  // 比赛阶段、血量或控制权变化时重新选点。
  void onConditionsChanged();
  void sendGoal(const std::string & point_name);
  void cancelCurrentGoal();

  void goalResponseCallback(GoalHandle::SharedPtr goal_handle, const std::string & point_name);
  void resultCallback(const GoalHandle::WrappedResult & result, const std::string & point_name);

  // 人工接管与超时重试
  void goalStatusCallback(const action_msgs::msg::GoalStatusArray::ConstSharedPtr msg);

  void watchdogTimerCallback();
  bool canSendGoals() const;
  void scheduleRetry(const std::string & point_name);

  // TF 和出生位姿校验分开看，方便逐项联调。
  void tfCallback(const tf2_msgs::msg::TFMessage::ConstSharedPtr msg);
  void verifiedStartCallback(
    const std_msgs::msg::Bool::ConstSharedPtr msg, const rclcpp::MessageInfo & info);

  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr game_progress_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr current_hp_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr maximum_hp_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr goal_status_sub_;

  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr verified_start_sub_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  GoalHandle::SharedPtr current_goal_handle_;

  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  std::unordered_map<std::string, GoalPoint> goal_points_;
  int game_start_progress_threshold_;  // 沿用旧参数名，实际判断阶段是否相等。
  int hp_return_threshold_;  // 满血的百分比

  double goal_timeout_sec_;
  int max_retries_;
  double retry_delay_sec_;

  bool use_arbitration_;
  double arbitration_resume_delay_sec_;
  double arbitration_status_stale_sec_;

  bool check_localization_;
  bool require_verified_start_{false};
  std::string localization_map_frame_;
  std::string localization_odom_frame_;

  int current_hp_{0};
  int maximum_hp_{0};

  enum class State
  {
    WAIT_GAME_START,
    GOING_CENTER,
    AT_CENTER,
    GOING_SPAWN,
    AT_SPAWN
  };
  State state_;
  bool game_started_;
  bool hp_low_;
  std::string current_goal_name_;
  bool goal_active_;
  std::uint64_t goal_request_id_{0};
  bool server_ready_;

  bool localization_ready_{false};
  StartLocalizationGate verified_start_;
  bool external_goal_active_{false};
  rclcpp::Time last_external_seen_;    // 上一次看到外部目标在执行
  rclcpp::Time last_status_msg_time_;  // 上一次收到任意 Action 状态

  std::array<uint8_t, 16> own_goal_uuid_{};
  bool has_own_goal_uuid_{false};

  rclcpp::Time goal_start_time_;
  bool goal_start_time_valid_{false};
  bool cancel_by_timeout_{false};
  rclcpp::Time timeout_cancel_issued_;
  int retry_count_{0};
  bool retry_pending_{false};
  bool goal_given_up_{false};  // 本轮重试次数已用完，等下一次状态变化。
  std::string retry_point_;
  rclcpp::Time retry_at_;
};

}  // namespace pb_nav_goal_decision

#endif  // PB_NAV_GOAL_DECISION__GOAL_DECISION_NODE_HPP_
