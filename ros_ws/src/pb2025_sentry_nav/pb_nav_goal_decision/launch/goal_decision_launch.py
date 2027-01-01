# 单独调试决策时使用。命名空间要和 Nav2 一致，才能收到裁判数据、TF 和目标状态。

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    decision = Node(
        package="pb_nav_goal_decision",
        executable="goal_decision_node",
        name="goal_decision_node",
        namespace="red_standard_robot1",
        output="screen",
        parameters=[{"config_file": ""}],  # 留空时读取包内的 goal_decision_params.yaml
    )
    return LaunchDescription([decision])
