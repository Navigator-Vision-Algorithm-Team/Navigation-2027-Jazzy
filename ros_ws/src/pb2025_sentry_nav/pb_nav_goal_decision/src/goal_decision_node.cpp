#include "pb_nav_goal_decision/goal_decision_node.hpp"

#include <chrono>
#include <fstream>
#include <stdexcept>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "action_msgs/msg/goal_status.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "yaml-cpp/yaml.h"

namespace pb_nav_goal_decision
{
namespace
{
// 发目标和监听状态必须用同一个 Action。
constexpr char kActionName[] = "navigate_to_pose";

// 请求取消后最多再等 5 秒。回执丢了，也能继续走重试流程。
constexpr double kTimeoutCancelGraceSec = 5.0;
}  // namespace

GoalDecisionNode::GoalDecisionNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("goal_decision_node", options),
  game_start_progress_threshold_(4),
  hp_return_threshold_(30),
  goal_timeout_sec_(60.0),
  max_retries_(2),
  retry_delay_sec_(3.0),
  use_arbitration_(true),
  arbitration_resume_delay_sec_(1.0),
  arbitration_status_stale_sec_(3.0),
  check_localization_(true),
  localization_map_frame_("map"),
  localization_odom_frame_("odom"),
  state_(State::WAIT_GAME_START),
  game_started_(false),
  hp_low_(false),
  current_goal_name_(""),
  goal_active_(false),
  server_ready_(false)
{
  std::string config_file = this->declare_parameter<std::string>("config_file", "");
  if (config_file.empty()) {
    try {
      config_file = ament_index_cpp::get_package_share_directory("pb_nav_goal_decision") +
                    "/config/goal_decision_params.yaml";
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Could not resolve default config path: %s", e.what());
    }
  }
  if (config_file.empty()) {
    RCLCPP_WARN(get_logger(), "Config file path is empty; using built-in defaults.");
  } else if (!std::ifstream(config_file)) {
    RCLCPP_WARN(get_logger(), "Config file not found: '%s' (using built-in defaults).",
                config_file.c_str());
  } else {
    loadConfig(config_file);
  }

  // 决策只听 referee/ 下的实时数据。info_relay/referee/ 留给联调查看。
  game_progress_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
    "referee/game_progress", 10,
    std::bind(&GoalDecisionNode::gameProgressCallback, this, std::placeholders::_1));
  current_hp_sub_ = this->create_subscription<std_msgs::msg::Int32>(
    "referee/current_hp", 10,
    std::bind(&GoalDecisionNode::currentHpCallback, this, std::placeholders::_1));
  maximum_hp_sub_ = this->create_subscription<std_msgs::msg::Int32>(
    "referee/maximum_hp", 10,
    std::bind(&GoalDecisionNode::maximumHpCallback, this, std::placeholders::_1));

  action_client_ = rclcpp_action::create_client<NavigateToPose>(this, kActionName);

  // 从 Action 状态里识别 RViz 和手柄发的目标，让人工操作先走。
  if (use_arbitration_) {
    goal_status_sub_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
      std::string(kActionName) + "/_action/status", 10,
      std::bind(&GoalDecisionNode::goalStatusCallback, this, std::placeholders::_1));
  }

  // 跟 Nav2 一样，监听机器人命名空间下的 TF。
  if (check_localization_) {
    tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "tf", 100, std::bind(&GoalDecisionNode::tfCallback, this, std::placeholders::_1));
    tf_static_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "tf_static", 100, std::bind(&GoalDecisionNode::tfCallback, this, std::placeholders::_1));
  }
  if (require_verified_start_) {
    // Bool 没有时间戳。同进程也走 DDS，才能检查发送时间。
    rclcpp::SubscriptionOptions sub_options;
    sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    verified_start_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "localization/ready", rclcpp::QoS(1).reliable().durability_volatile(),
      std::bind(&GoalDecisionNode::verifiedStartCallback, this, std::placeholders::_1,
        std::placeholders::_2), sub_options);
    RCLCPP_INFO(get_logger(), "Waiting for verified startup localization on localization/ready.");
  }

  watchdog_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&GoalDecisionNode::watchdogTimerCallback, this));

  RCLCPP_INFO(get_logger(), "GoalDecisionNode started (state=WAIT_GAME_START).");
}

void GoalDecisionNode::loadConfig(const std::string & filepath)
{
  try {
    const YAML::Node root = YAML::LoadFile(filepath);

    if (root["goal_points"]) {
      for (const auto & node : root["goal_points"]) {
        const std::string name = node["name"].as<std::string>();
        GoalPoint gp;
        gp.frame_id = node["frame_id"].as<std::string>("map");
        gp.x = node["x"].as<double>(0.0);
        gp.y = node["y"].as<double>(0.0);
        gp.yaw = node["yaw"].as<double>(0.0);
        goal_points_[name] = gp;
        RCLCPP_INFO(get_logger(), "Loaded goal point '%s': frame=%s x=%.2f y=%.2f yaw=%.2f",
                    name.c_str(), gp.frame_id.c_str(), gp.x, gp.y, gp.yaw);
      }
    }

    if (root["decisions"]) {
      const auto & d = root["decisions"];
      game_start_progress_threshold_ = d["game_start_progress_threshold"].as<int>(4);
      hp_return_threshold_ = d["hp_return_threshold"].as<int>(30);
    }

    if (root["safety"]) {
      const auto & s = root["safety"];
      goal_timeout_sec_ = s["goal_timeout_sec"].as<double>(goal_timeout_sec_);
      max_retries_ = s["max_retries"].as<int>(max_retries_);
      retry_delay_sec_ = s["retry_delay_sec"].as<double>(retry_delay_sec_);
    }

    if (root["arbitration"]) {
      const auto & a = root["arbitration"];
      use_arbitration_ = a["enable"].as<bool>(use_arbitration_);
      arbitration_resume_delay_sec_ =
        a["resume_delay_sec"].as<double>(arbitration_resume_delay_sec_);
      arbitration_status_stale_sec_ =
        a["status_stale_sec"].as<double>(arbitration_status_stale_sec_);
    }

    if (root["localization"]) {
      const auto & l = root["localization"];
      check_localization_ = l["check_ready"].as<bool>(check_localization_);
      require_verified_start_ = l["require_verified_start"].as<bool>(false);
      localization_map_frame_ = l["map_frame"].as<std::string>(localization_map_frame_);
      localization_odom_frame_ = l["odom_frame"].as<std::string>(localization_odom_frame_);
    }

    if (goal_points_.find("center") == goal_points_.end() ||
        goal_points_.find("spawn") == goal_points_.end()) {
      RCLCPP_WARN(get_logger(),
                  "Config missing required points 'center' and/or 'spawn'!");
    }
    RCLCPP_INFO(get_logger(), "Config loaded: game_start_progress_threshold=%d, hp_return_threshold=%d%%",
                game_start_progress_threshold_, hp_return_threshold_);
    RCLCPP_INFO(get_logger(),
                "Safety: goal_timeout=%.1fs, max_retries=%d, retry_delay=%.1fs",
                goal_timeout_sec_, max_retries_, retry_delay_sec_);
    RCLCPP_INFO(get_logger(),
                "Arbitration: %s (resume_delay=%.1fs, status_stale=%.1fs); "
                "localization check: %s (%s -> %s)",
                use_arbitration_ ? "enabled" : "disabled",
                arbitration_resume_delay_sec_, arbitration_status_stale_sec_,
                check_localization_ ? "enabled" : "disabled",
                localization_map_frame_.c_str(), localization_odom_frame_.c_str());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Failed to load config '%s': %s",
                 filepath.c_str(), e.what());
  }
}

GoalDecisionNode::NavigateToPose::Goal
GoalDecisionNode::buildGoalMsg(const std::string & point_name)
{
  auto it = goal_points_.find(point_name);
  if (it == goal_points_.end()) {
    RCLCPP_ERROR(get_logger(), "Unknown goal point '%s'!", point_name.c_str());
    return NavigateToPose::Goal();
  }
  const GoalPoint & gp = it->second;

  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = this->now();
  pose.header.frame_id = gp.frame_id;
  pose.pose.position.x = gp.x;
  pose.pose.position.y = gp.y;
  pose.pose.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, gp.yaw);
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();

  NavigateToPose::Goal goal;
  goal.pose = pose;
  goal.behavior_tree = "";  // 走 Nav2 配置的默认行为树。
  return goal;
}

void GoalDecisionNode::gameProgressCallback(
  const std_msgs::msg::UInt8::ConstSharedPtr msg)
{
  const int progress = static_cast<int>(msg->data);
  // 4 是比赛中，5 已经进入结算。这里要精确匹配阶段。
  const bool started = progress == game_start_progress_threshold_;
  if (started == game_started_) {
    return;
  }
  game_started_ = started;
  RCLCPP_INFO(get_logger(), "Game started = %d (game_progress=%d, threshold=%d)",
              game_started_, progress, game_start_progress_threshold_);
  if (game_started_) {
    onConditionsChanged();
    return;
  }

  // 离开比赛阶段后，迟到的 Goal 回执也不能触发下一次重试。
  cancelCurrentGoal();
  ++goal_request_id_;
  current_goal_handle_.reset();
  current_goal_name_.clear();
  goal_active_ = false;
  goal_start_time_valid_ = false;
  cancel_by_timeout_ = false;
  retry_pending_ = false;
  retry_count_ = 0;
  goal_given_up_ = false;
  state_ = State::WAIT_GAME_START;
}

void GoalDecisionNode::currentHpCallback(
  const std_msgs::msg::Int32::ConstSharedPtr msg)
{
  current_hp_ = static_cast<int>(msg->data);
  recomputeHpLow();
}

void GoalDecisionNode::maximumHpCallback(
  const std_msgs::msg::Int32::ConstSharedPtr msg)
{
  maximum_hp_ = static_cast<int>(msg->data);
  recomputeHpLow();
}

void GoalDecisionNode::recomputeHpLow()
{
  const int cur = current_hp_;
  const int max = maximum_hp_;
  const bool low = (max > 0) && (cur <= static_cast<double>(max) * hp_return_threshold_ / 100.0);
  if (low != hp_low_) {
    hp_low_ = low;
    RCLCPP_INFO(get_logger(), "HP low = %d (current_hp=%d, max_hp=%d, threshold=%d%%)",
                hp_low_, cur, max, hp_return_threshold_);
    onConditionsChanged();
  }
}

void GoalDecisionNode::onConditionsChanged()
{
  if (!canSendGoals()) {
    return;
  }

  // 同一轮里可能同时收到开赛和低血量，处理到状态稳定为止。
  for (int i = 0; i < 4; ++i) {
    bool acted = false;
    switch (state_) {
      case State::WAIT_GAME_START:
        if (game_started_) {
          retry_count_ = 0;
          goal_given_up_ = false;
          // 等定位期间血量已经偏低，就直接回补给点。
          if (require_verified_start_ && hp_low_) {
            sendGoal("spawn");
            state_ = State::GOING_SPAWN;
          } else {
            sendGoal("center");
            state_ = State::GOING_CENTER;
          }
          acted = true;
        }
        break;
      case State::GOING_CENTER:
      case State::AT_CENTER:
        if (hp_low_) {
          retry_count_ = 0;
          goal_given_up_ = false;
          cancelCurrentGoal();
          sendGoal("spawn");
          state_ = State::GOING_SPAWN;
          acted = true;
        }
        break;
      case State::GOING_SPAWN:
      case State::AT_SPAWN:
        if (game_started_ && !hp_low_) {
          retry_count_ = 0;
          goal_given_up_ = false;
          sendGoal("center");
          state_ = State::GOING_CENTER;
          acted = true;
        }
        break;
    }
    if (!acted) {
      break;
    }
  }

  // 人工接管结束后补发被打断的目标，已有重试计划时等它到期。
  if (!goal_active_ && !retry_pending_ && !goal_given_up_) {
    if (state_ == State::GOING_CENTER) {
      RCLCPP_INFO(get_logger(), "No goal in flight while GOING_CENTER; re-sending 'center'.");
      sendGoal("center");
    } else if (state_ == State::GOING_SPAWN) {
      RCLCPP_INFO(get_logger(), "No goal in flight while GOING_SPAWN; re-sending 'spawn'.");
      sendGoal("spawn");
    }
  }
}

void GoalDecisionNode::sendGoal(const std::string & point_name)
{
  if (!canSendGoals() || !action_client_->action_server_is_ready()) {
    return;
  }
  if (goal_active_ && current_goal_name_ == point_name) {
    return;
  }

  const auto goal = buildGoalMsg(point_name);
  current_goal_name_ = point_name;
  goal_active_ = true;
  cancel_by_timeout_ = false;
  goal_start_time_valid_ = false;  // 等 Nav2 接受目标再开始计时。
  retry_pending_ = false;

  RCLCPP_INFO(get_logger(), "Sending goal '%s' (frame=%s).",
              point_name.c_str(), goal.pose.header.frame_id.c_str());

  const std::string captured = point_name;
  const auto request_id = ++goal_request_id_;
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions send_goal_options;
  send_goal_options.goal_response_callback =
    [this, captured, request_id](GoalHandle::SharedPtr goal_handle) {
      if (request_id != goal_request_id_) {
        if (goal_handle) {
          action_client_->async_cancel_goal(goal_handle);
        }
        return;
      }
      this->goalResponseCallback(goal_handle, captured);
    };
  action_client_->async_send_goal(goal, send_goal_options);
}

void GoalDecisionNode::cancelCurrentGoal()
{
  if (current_goal_handle_) {
    RCLCPP_INFO(get_logger(), "Canceling current goal '%s'.", current_goal_name_.c_str());
    action_client_->async_cancel_goal(current_goal_handle_);
  }
}

void GoalDecisionNode::goalResponseCallback(
  GoalHandle::SharedPtr goal_handle, const std::string & point_name)
{
  if (!goal_handle) {
    RCLCPP_ERROR(get_logger(), "Goal '%s' was rejected by server.", point_name.c_str());
    goal_active_ = false;
    goal_start_time_valid_ = false;
    scheduleRetry(point_name);
    return;
  }
  verified_start_.firstGoalAccepted();
  current_goal_handle_ = goal_handle;
  // 同一坐标也可能是 RViz 点的，用 UUID 认出自己发的目标。
  own_goal_uuid_ = goal_handle->get_goal_id();
  has_own_goal_uuid_ = true;
  goal_start_time_ = this->now();
  goal_start_time_valid_ = true;
  RCLCPP_INFO(get_logger(), "Goal '%s' accepted by server.", point_name.c_str());

  const std::string captured = point_name;
  const auto request_id = goal_request_id_;
  auto result_future = action_client_->async_get_result(
    goal_handle,
    [this, captured, request_id](const GoalHandle::WrappedResult & result) {
      if (request_id == goal_request_id_) {
        this->resultCallback(result, captured);
      }
    });
  (void)result_future;
}

void GoalDecisionNode::resultCallback(
  const GoalHandle::WrappedResult & result, const std::string & point_name)
{
  if (point_name != current_goal_name_) {
    return;
  }
  goal_active_ = false;
  goal_start_time_valid_ = false;
  current_goal_handle_.reset();

  const bool succeeded = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
  const bool timed_out = cancel_by_timeout_;
  cancel_by_timeout_ = false;

  RCLCPP_INFO(get_logger(), "Goal '%s' finished (code=%d, success=%d, timed_out=%d).",
              point_name.c_str(), static_cast<int>(result.code), succeeded, timed_out);

  if (succeeded) {
    retry_count_ = 0;
    goal_given_up_ = false;
    if (point_name == "center") {
      state_ = State::AT_CENTER;
    } else if (point_name == "spawn") {
      state_ = State::AT_SPAWN;
    }
    // 到达补给点时可能已经回满血，立刻再看一次该去哪。
    onConditionsChanged();
    return;
  }

  if (result.code == rclcpp_action::ResultCode::CANCELED) {
    if (timed_out) {
      // 超时取消算一次失败。
      scheduleRetry(point_name);
    } else {
      // 切换目标或人工接管时的取消不占重试次数。
      RCLCPP_WARN(get_logger(), "Goal '%s' was canceled externally; not retrying.",
                  point_name.c_str());
    }
    onConditionsChanged();
    return;
  }

  if (external_goal_active_) {
    RCLCPP_WARN(get_logger(), "Goal '%s' failed while a manual goal is active; retry deferred.",
                point_name.c_str());
  } else {
    scheduleRetry(point_name);
  }
  onConditionsChanged();
}

bool GoalDecisionNode::canSendGoals() const
{
  if (!game_started_ || !server_ready_) {
    return false;
  }
  if (check_localization_ && !localization_ready_) {
    return false;
  }
  if (require_verified_start_ && !verified_start_.allows(StartLocalizationGate::Clock::now())) {
    return false;
  }
  if (use_arbitration_ && external_goal_active_) {
    return false;
  }
  return true;
}

void GoalDecisionNode::verifiedStartCallback(
  const std_msgs::msg::Bool::ConstSharedPtr msg, const rclcpp::MessageInfo & info)
{
  const auto now = StartLocalizationGate::Clock::now();
  const bool previously_allowed = verified_start_.allows(now);
  // 两个节点在同一台车上，用系统时间计算消息年龄，避免仿真时钟影响判断。
  const auto published_ns = info.get_rmw_message_info().source_timestamp;
  if (msg->data && published_ns <= 0) {
    RCLCPP_WARN_ONCE(get_logger(), "Ignoring localization/ready without a DDS source timestamp.");
  }
  const auto wall_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch());
  const auto age = published_ns > 0 ?
    wall_now - std::chrono::nanoseconds(published_ns) : std::chrono::nanoseconds::max();
  verified_start_.observe(msg->data, now, age);
  if (!previously_allowed && verified_start_.allows(now)) {
    RCLCPP_INFO(get_logger(), "Received fresh verified startup localization.");
    onConditionsChanged();
  }
}

void GoalDecisionNode::tfCallback(const tf2_msgs::msg::TFMessage::ConstSharedPtr msg)
{
  if (localization_ready_) {
    return;
  }
  for (const auto & transform : msg->transforms) {
    if (transform.header.frame_id == localization_map_frame_ &&
        transform.child_frame_id == localization_odom_frame_)
    {
      localization_ready_ = true;
      RCLCPP_INFO(get_logger(), "Localization is ready ('%s' -> '%s' seen on tf).",
                  localization_map_frame_.c_str(), localization_odom_frame_.c_str());
      onConditionsChanged();
      return;
    }
  }
}

void GoalDecisionNode::goalStatusCallback(
  const action_msgs::msg::GoalStatusArray::ConstSharedPtr msg)
{
  last_status_msg_time_ = this->now();

  bool external_active = false;
  for (const auto & status : msg->status_list) {
    const bool active =
      (status.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED) ||
      (status.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING);
    if (!active) {
      continue;
    }
    if (has_own_goal_uuid_ && status.goal_info.goal_id.uuid == own_goal_uuid_) {
      continue;  // 跳过自己发的目标。
    }
    external_active = true;
    break;
  }

  if (external_active) {
    last_external_seen_ = this->now();
    if (!external_goal_active_) {
      external_goal_active_ = true;
      RCLCPP_INFO(get_logger(),
                  "A manual/external goal (RViz or joystick) became active; standing by.");
    }
  }
  // 手柄会连续发点，短暂的空档也算人工接管，由定时器判断何时恢复。
}

void GoalDecisionNode::scheduleRetry(const std::string & point_name)
{
  if (max_retries_ <= 0 || retry_count_ >= max_retries_) {
    goal_given_up_ = true;
    RCLCPP_ERROR(get_logger(),
                 "Goal '%s' failed and the retry budget (%d) is exhausted; giving up "
                 "until the conditions change again.", point_name.c_str(), max_retries_);
    return;
  }
  ++retry_count_;
  retry_pending_ = true;
  retry_point_ = point_name;
  retry_at_ = this->now() + rclcpp::Duration::from_seconds(retry_delay_sec_);
  RCLCPP_WARN(get_logger(), "Goal '%s' failed; retry %d/%d scheduled in %.1f s.",
              point_name.c_str(), retry_count_, max_retries_, retry_delay_sec_);
}

void GoalDecisionNode::watchdogTimerCallback()
{
  if (!server_ready_ && action_client_->action_server_is_ready()) {
    server_ready_ = true;
    RCLCPP_INFO(get_logger(), "navigate_to_pose action server is ready.");
    onConditionsChanged();
  }
  if (!server_ready_) {
    return;
  }

  const rclcpp::Time now = this->now();

  if (external_goal_active_) {
    const double quiet = (now - last_external_seen_).seconds();
    const double stale = (now - last_status_msg_time_).seconds();
    if (quiet >= arbitration_resume_delay_sec_ || stale > arbitration_status_stale_sec_) {
      external_goal_active_ = false;
      RCLCPP_INFO(get_logger(),
                  "Manual/external goal released (quiet=%.1fs, no_status=%.1fs); resuming decision.",
                  quiet, stale);
      onConditionsChanged();
    }
  }

  if (goal_active_ && goal_start_time_valid_ &&
      (now - goal_start_time_).seconds() > goal_timeout_sec_)
  {
    if (!cancel_by_timeout_) {
      RCLCPP_WARN(get_logger(), "Goal '%s' exceeded the %.1f s timeout; canceling.",
                  current_goal_name_.c_str(), goal_timeout_sec_);
      cancel_by_timeout_ = true;
      timeout_cancel_issued_ = now;
      cancelCurrentGoal();
    } else if ((now - timeout_cancel_issued_).seconds() > kTimeoutCancelGraceSec) {
      // 取消回执一直没到，按本轮失败处理。
      RCLCPP_ERROR(get_logger(),
                   "No result %.1f s after canceling timed-out goal '%s'; writing it off.",
                   kTimeoutCancelGraceSec, current_goal_name_.c_str());
      const std::string failed_point = current_goal_name_;
      goal_active_ = false;
      goal_start_time_valid_ = false;
      cancel_by_timeout_ = false;
      current_goal_handle_.reset();
      scheduleRetry(failed_point);
      onConditionsChanged();
    }
  }

  // 重试前再看一遍比赛阶段、定位和手动接管状态。
  if (retry_pending_ && (now - retry_at_).seconds() >= 0.0 && canSendGoals()) {
    retry_pending_ = false;
    RCLCPP_WARN(get_logger(), "Retrying goal '%s' (%d/%d).",
                retry_point_.c_str(), retry_count_, max_retries_);
    sendGoal(retry_point_);
    if (!goal_active_) {
      onConditionsChanged();
    }
  }
}

}  // namespace pb_nav_goal_decision

RCLCPP_COMPONENTS_REGISTER_NODE(pb_nav_goal_decision::GoalDecisionNode)
