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

#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace pb_nav2_plugins
{
class RecoveryGoalUpdated : public BT::ConditionNode
{
public:
  RecoveryGoalUpdated(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals")};
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    std::vector<geometry_msgs::msg::PoseStamped> goals;
    const bool has_goal = static_cast<bool>(getInput("goal", goal));
    const bool has_goals = static_cast<bool>(getInput("goals", goals));
    if (!has_goal && !has_goals) {
      return BT::NodeStatus::FAILURE;
    }
    const bool changed = initialized_ && (has_goal != has_goal_ || has_goals != has_goals_ ||
      (has_goal && goal != goal_) || (has_goals && goals != goals_));
    // Reactive controls reset a failed condition to IDLE on every tick. Keep the
    // snapshot independent of status so a new Goal can cancel an active retreat.
    goal_ = goal;
    goals_ = goals;
    has_goal_ = has_goal;
    has_goals_ = has_goals;
    initialized_ = true;
    return changed ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  bool initialized_{false}, has_goal_{false}, has_goals_{false};
  geometry_msgs::msg::PoseStamped goal_;
  std::vector<geometry_msgs::msg::PoseStamped> goals_;
};
}  // namespace pb_nav2_plugins

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb_nav2_plugins::RecoveryGoalUpdated>("RecoveryGoalUpdated");
}
