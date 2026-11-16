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
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "behaviortree_cpp/actions/sleep_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "gtest/gtest.h"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
struct Trace
{
  int plans{0}, follows{0}, waits{0}, backups{0}, canceled_backups{0}, canceled_follows{0};
  uint16_t planner_error{0}, controller_error{105};
  double robot_x{0.0}, distance{0.0}, speed{0.0}, allowance{0.0};
  int long_waits{0}, settle_waits{0};
  double last_pause{0.0};
  bool hold_backup{false}, reject_wait{false}, omit_planner_result{false},
    omit_controller_result{false}, hold_follow{false}, finish_old_follow{false},
    hold_plan{false}, prune_goals{false}, backup_success{false};
};

class ActionBoundary : public BT::StatefulActionNode
{
public:
  ActionBoundary(const std::string & name, const BT::NodeConfig & config, std::string role)
  : BT::StatefulActionNode(name, config), role_(std::move(role)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("input_goals"),
      BT::OutputPort<std::vector<geometry_msgs::msg::PoseStamped>>("output_goals"),
      BT::BidirectionalPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<std::string>("planner_id"), BT::InputPort<std::string>("controller_id"),
      BT::OutputPort<uint16_t>("error_code_id"), BT::InputPort<double>("backup_dist"),
      BT::InputPort<double>("backup_speed"), BT::InputPort<double>("time_allowance"),
      BT::InputPort<double>("wait_duration"), BT::InputPort<unsigned>("msec"),
      BT::InputPort<double>("radius"),
      BT::InputPort<std::string>("service_name")};
  }

  BT::NodeStatus onStart() override
  {
    auto trace = config().blackboard->get<std::shared_ptr<Trace>>("trace");
    if (role_ == "plan") {
      ++trace->plans;
      if (!trace->omit_planner_result) {setOutput("error_code_id", trace->planner_error);}
      nav_msgs::msg::Path path;
      path.poses.push_back(config().blackboard->get<geometry_msgs::msg::PoseStamped>("goal"));
      setOutput("path", path);
      if (trace->hold_plan) {return BT::NodeStatus::RUNNING;}
      return (trace->omit_planner_result || trace->planner_error) ?
             BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    }
    if (role_ == "follow") {
      ++trace->follows;
      const auto goal = config().blackboard->get<geometry_msgs::msg::PoseStamped>("goal");
      const bool near_goal = std::abs(trace->robot_x - goal.pose.position.x) <= 0.15;
      if (!trace->omit_controller_result) {
        setOutput("error_code_id", static_cast<uint16_t>(near_goal ? 0 : trace->controller_error));
      }
      if (trace->hold_follow && !near_goal) {return BT::NodeStatus::RUNNING;}
      return near_goal ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    if (role_ == "wait") {
      if (trace->reject_wait) {return BT::NodeStatus::FAILURE;}
      ++trace->waits;
      double duration = 0.0;
      if (config().input_ports.count("msec")) {
        unsigned msec = 0;
        getInput("msec", msec);
        duration = msec / 1000.0;
      } else {
        getInput("wait_duration", duration);
      }
      trace->long_waits += duration >= 1.0;
      trace->settle_waits += duration == 3.0;
      trace->last_pause = duration;
      return BT::NodeStatus::RUNNING;
    }
    if (role_ == "backup") {
      ++trace->backups;
      getInput("backup_dist", trace->distance);
      getInput("backup_speed", trace->speed);
      getInput("time_allowance", trace->allowance);
      if (trace->hold_backup) {return BT::NodeStatus::RUNNING;}
      return trace->backup_success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    if (role_ == "remove") {
      std::vector<geometry_msgs::msg::PoseStamped> goals;
      getInput("input_goals", goals);
      if (trace->prune_goals && goals.size() > 1) {goals.erase(goals.begin());}
      setOutput("output_goals", goals);
    }
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus onRunning() override
  {
    const auto trace = config().blackboard->get<std::shared_ptr<Trace>>("trace");
    if (role_ == "follow") {
      return trace->finish_old_follow ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
    }
    if (role_ == "plan" && trace->hold_plan) {return BT::NodeStatus::RUNNING;}
    return role_ == "backup" ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
  }
  void onHalted() override
  {
    if (role_ == "follow") {
      ++config().blackboard->get<std::shared_ptr<Trace>>("trace")->canceled_follows;
    }
    if (role_ == "backup") {
      ++config().blackboard->get<std::shared_ptr<Trace>>("trace")->canceled_backups;
    }
  }

private:
  std::string role_;
};

class GoalRetentionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    for (const auto & name : {"nav2_recovery_node_bt_node", "nav2_pipeline_sequence_bt_node",
        "nav2_rate_controller_bt_node", "nav2_round_robin_node_bt_node",
        "pb_recovery_goal_updated_bt_node",
        "nav2_would_a_controller_recovery_help_condition_bt_node"})
    {
      factory_.registerFromPlugin(BT::SharedLibrary::getOSName(name));
    }
    for (const auto & entry : std::vector<std::pair<std::string, std::string>>{
        {"ComputePathToPose", "plan"}, {"ComputePathThroughPoses", "plan"},
        {"FollowPath", "follow"}, {"Wait", "wait"}, {"TestPause", "wait"}, {"BackUp", "backup"},
        {"RemovePassedGoals", "remove"}, {"ClearEntireCostmap", "clear"}})
    {
      factory_.registerBuilder<ActionBoundary>(entry.first,
        [role = entry.second](const std::string & name, const BT::NodeConfig & config) {
          return std::make_unique<ActionBoundary>(name, config, role);
        });
    }
    factory_.addSubstitutionRule("*Sleep*", std::string("TestPause"));
    board_ = BT::Blackboard::create();
    board_->set("node", rclcpp::Node::make_shared("goal_retention_isolated_test"));
    board_->set("trace", trace_);
    board_->set("compute_path_error_code", static_cast<uint16_t>(0));
    board_->set("follow_path_error_code", static_cast<uint16_t>(0));
    setGoal(10.0);
  }
  void setGoal(double x)
  {
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = x;
    goal.pose.orientation.w = 1.0;
    board_->set("goal", goal);
    board_->set("goals", std::vector<geometry_msgs::msg::PoseStamped>{goal});
  }
  BT::Tree tree(const std::string & kind = "navigate_to_pose")
  {
    return factory_.createTreeFromFile(std::string(PB_NAV_TREE_DIR) + "/" + kind +
      "_w_replanning_and_recovery.xml", board_);
  }
  bool pending(BT::Tree & tree, int ticks)
  {
    for (int i = 0; i < ticks; ++i) {
      if (tree.tickOnce() != BT::NodeStatus::RUNNING) {return false;}
    }
    return true;
  }
  BT::NodeStatus finish(BT::Tree & tree)
  {
    auto status = BT::NodeStatus::RUNNING;
    for (int i = 0; i < 100 && status == BT::NodeStatus::RUNNING; ++i) {status = tree.tickOnce();}
    return status;
  }
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr board_;
  std::shared_ptr<Trace> trace_{std::make_shared<Trace>()};
};

TEST_F(GoalRetentionTest, BothTreesKeepGoalBeyondPreviousRetryLimitUntilNear)
{
  for (const std::string kind : {"navigate_to_pose", "navigate_through_poses"}) {
    *trace_ = Trace{};
    auto t = tree(kind);
    ASSERT_TRUE(pending(t, 1000));
    EXPECT_GT(trace_->plans, 20);
    EXPECT_GT(trace_->backups, 20);
    EXPECT_DOUBLE_EQ(board_->get<geometry_msgs::msg::PoseStamped>("goal").pose.position.x, 10.0);
    trace_->robot_x = 9.9;
    EXPECT_EQ(finish(t), BT::NodeStatus::SUCCESS);
  }
}
TEST_F(GoalRetentionTest, FailedRetreatIsRetriedBeforeAnotherPathFollow)
{
  auto t = tree();
  for (int i = 0; i < 50 && trace_->backups < 2; ++i) {
    ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  }
  EXPECT_EQ(trace_->backups, 2);
  EXPECT_EQ(trace_->follows, 1);
  EXPECT_EQ(trace_->settle_waits, 0);
  EXPECT_DOUBLE_EQ(trace_->distance, 0.5);
  EXPECT_DOUBLE_EQ(trace_->speed, 1.0);
  EXPECT_DOUBLE_EQ(trace_->allowance, 3.0);
}
TEST_F(GoalRetentionTest, NoExitWaitsAndKeepsGoalWithoutReportingSuccess)
{
  auto t = tree();
  ASSERT_TRUE(pending(t, 400));
  EXPECT_GT(trace_->long_waits, 0);
  EXPECT_GT(trace_->backups, 10);
  t.haltTree();
  EXPECT_EQ(t.rootNode()->status(), BT::NodeStatus::IDLE);
}
TEST_F(GoalRetentionTest, PlannerFailuresKeepGoalWithoutBlindRetreatOrStaleControllerErrors)
{
  for (uint16_t code : {202, 204, 206, 208, 302, 304, 306, 308}) {
    *trace_ = Trace{};
    trace_->planner_error = code;
    auto t = tree(code >= 300 ? "navigate_through_poses" : "navigate_to_pose");
    ASSERT_TRUE(pending(t, 1));
    board_->set("follow_path_error_code", static_cast<uint16_t>(105));
    ASSERT_TRUE(pending(t, 100));
    EXPECT_EQ(trace_->backups, 0);
    EXPECT_GT(trace_->long_waits, 0);
  }
}
TEST_F(GoalRetentionTest, OccupiedStartRetriesForBothPlannerActionTypes)
{
  for (uint16_t code : {205, 305}) {
    *trace_ = Trace{};
    trace_->planner_error = code;
    auto t = tree(code >= 300 ? "navigate_through_poses" : "navigate_to_pose");
    ASSERT_TRUE(pending(t, 300));
    EXPECT_GT(trace_->backups, 10);
    trace_->planner_error = 0;
    trace_->robot_x = 9.9;
    EXPECT_EQ(finish(t), BT::NodeStatus::SUCCESS);
  }
}
TEST_F(GoalRetentionTest, ControllerTfOrUnknownFailureWaitsWithoutBlindMotion)
{
  for (uint16_t code : {100, 102}) {
    *trace_ = Trace{};
    trace_->controller_error = code;
    auto t = tree();
    ASSERT_TRUE(pending(t, 100));
    EXPECT_EQ(trace_->backups, 0);
    EXPECT_GT(trace_->long_waits, 0);
  }
}
TEST_F(GoalRetentionTest, ReplacingGoalInterruptsRunningRetreat)
{
  for (const std::string kind : {"navigate_to_pose", "navigate_through_poses"}) {
    *trace_ = Trace{};
    setGoal(10.0);
    trace_->hold_backup = true;
    auto t = tree(kind);
    for (int i = 0; i < 50 && trace_->backups == 0; ++i) {
      ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
    }
    ASSERT_EQ(trace_->backups, 1);
    setGoal(12.0);
    trace_->robot_x = 12.0;
    EXPECT_EQ(finish(t), BT::NodeStatus::SUCCESS);
    EXPECT_GT(trace_->canceled_backups, 0);
  }
}
TEST_F(GoalRetentionTest, CancelHaltsRunningRetreat)
{
  trace_->hold_backup = true;
  auto t = tree();
  for (int i = 0; i < 50 && trace_->backups == 0; ++i) {
    ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  }
  ASSERT_EQ(trace_->backups, 1);
  t.haltTree();
  EXPECT_EQ(t.rootNode()->status(), BT::NodeStatus::IDLE);
  EXPECT_GT(trace_->canceled_backups, 0);
}
TEST_F(GoalRetentionTest, PauseYieldsEvenIfWaitActionServerFails)
{
  trace_->reject_wait = true;
  factory_.clearSubstitutionRules();
  auto t = tree();
  const auto before = std::chrono::steady_clock::now();
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_LT(std::chrono::steady_clock::now() - before, std::chrono::milliseconds(100));
  EXPECT_EQ(trace_->backups, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(trace_->backups, 1);
  t.haltTree();
  EXPECT_EQ(t.rootNode()->status(), BT::NodeStatus::IDLE);
}
TEST_F(GoalRetentionTest, MissingActionResultCannotReusePreviousMotionError)
{
  for (const std::string kind : {"navigate_to_pose", "navigate_through_poses"}) {
    *trace_ = Trace{};
    trace_->omit_planner_result = true;
    auto t = tree(kind);
    ASSERT_TRUE(pending(t, 1));
    board_->set("compute_path_error_code", static_cast<uint16_t>(205));
    board_->set("follow_path_error_code", static_cast<uint16_t>(105));
    ASSERT_TRUE(pending(t, 100));
    EXPECT_EQ(trace_->backups, 0);
    trace_->omit_planner_result = false;
    trace_->omit_controller_result = true;
    ASSERT_TRUE(pending(t, 100));
    EXPECT_EQ(trace_->backups, 0);
    EXPECT_GT(trace_->long_waits, 0);
  }
}
TEST_F(GoalRetentionTest, OldPathSuccessCannotFinishReplacementGoal)
{
  for (const std::string kind : {"navigate_to_pose", "navigate_through_poses"}) {
    *trace_ = Trace{};
    setGoal(10.0);
    trace_->hold_follow = true;
    auto t = tree(kind);
    ASSERT_TRUE(pending(t, 2));
    ASSERT_EQ(trace_->follows, 1);
    setGoal(12.0);
    trace_->hold_plan = true;
    trace_->finish_old_follow = true;
    ASSERT_TRUE(pending(t, 20));
    EXPECT_GT(trace_->canceled_follows, 0);
    trace_->hold_plan = false;
    trace_->robot_x = 12.0;
    EXPECT_EQ(finish(t), BT::NodeStatus::SUCCESS);
  }
}
TEST_F(GoalRetentionTest, ConsecutiveGoalUpdatesCannotReportSuccessFromHandoff)
{
  trace_->hold_follow = true;
  auto t = tree();
  ASSERT_TRUE(pending(t, 2));
  setGoal(12.0);
  ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  setGoal(14.0);
  trace_->hold_plan = true;
  ASSERT_TRUE(pending(t, 20));
  EXPECT_DOUBLE_EQ(board_->get<geometry_msgs::msg::PoseStamped>("goal").pose.position.x, 14.0);
  EXPECT_GT(trace_->canceled_follows, 0);
}
TEST_F(GoalRetentionTest, RemovingPassedWaypointPreservesFinalGoal)
{
  auto final_goal = board_->get<geometry_msgs::msg::PoseStamped>("goal");
  auto passed_goal = final_goal;
  passed_goal.pose.position.x = 0.0;
  board_->set("goals", std::vector<geometry_msgs::msg::PoseStamped>{passed_goal, final_goal});
  trace_->prune_goals = true;
  trace_->hold_follow = true;
  auto t = tree("navigate_through_poses");
  ASSERT_TRUE(pending(t, 50));
  const auto remaining = board_->get<std::vector<geometry_msgs::msg::PoseStamped>>("goals");
  ASSERT_EQ(remaining.size(), 1u);
  EXPECT_EQ(remaining.back(), final_goal);
  EXPECT_GT(trace_->canceled_follows, 0);
  trace_->robot_x = 9.9;
  trace_->finish_old_follow = true;
  EXPECT_EQ(finish(t), BT::NodeStatus::SUCCESS);
}
TEST_F(GoalRetentionTest, SuccessfulRetreatSettlesForThreeSecondsBeforeReplanning)
{
  for (const std::string kind : {"navigate_to_pose", "navigate_through_poses"}) {
    *trace_ = Trace{};
    trace_->backup_success = true;
    auto t = tree(kind);
    for (int i = 0; i < 50 && trace_->settle_waits == 0; ++i) {
      ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
    }
    ASSERT_EQ(trace_->settle_waits, 1);
    EXPECT_DOUBLE_EQ(trace_->last_pause, 3.0);
    EXPECT_EQ(trace_->plans, 1);
    EXPECT_EQ(trace_->follows, 1);
    EXPECT_EQ(trace_->backups, 1);
    ASSERT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
    EXPECT_GT(trace_->plans, 1);
  }
}
}  // namespace
