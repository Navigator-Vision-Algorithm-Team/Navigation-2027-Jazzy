"""Exercise the installed decision process against an isolated Nav2 action double."""

from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from time import monotonic
from uuid import uuid4

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, UInt8
from tf2_msgs.msg import TFMessage


def test_first_match_goal_waits_for_verification(monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    namespace = '/test_decision_' + uuid4().hex
    context = Context()
    rclpy.init(args=[], context=context)
    node = Node('referee_and_nav2', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    game = node.create_publisher(UInt8, 'referee/game_progress', 1)
    hp = node.create_publisher(Int32, 'referee/current_hp', 1)
    max_hp = node.create_publisher(Int32, 'referee/maximum_hp', 1)
    tf = node.create_publisher(TFMessage, 'tf', 1)
    ready = node.create_publisher(Bool, 'localization/ready', 1)

    center_x, spawn_x, manual_x = 2.6, 0.5, 9.0
    requests = []
    completed = []

    def accept_goal(goal):
        x = goal.pose.pose.position.x
        requests.append(x)
        if x == center_x and requests.count(center_x) == 1:
            return GoalResponse.REJECT  # 首次被拒后，重试前仍要检查定位。
        return GoalResponse.ACCEPT

    def execute(handle):
        completed.append(handle.request.pose.pose.position.x)
        handle.succeed()
        return NavigateToPose.Result()

    server = ActionServer(
        node, NavigateToPose, 'navigate_to_pose', execute, goal_callback=accept_goal,
    )
    manual = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    executable = (
        Path(get_package_prefix('pb_nav_goal_decision')) /
        'lib' / 'pb_nav_goal_decision' / 'goal_decision_node'
    )

    def reached(predicate, timeout):
        end = monotonic() + timeout
        while not predicate() and monotonic() < end:
            executor.spin_once(timeout_sec=0.05)
        return predicate()

    try:
        with TemporaryDirectory() as directory:
            config = Path(directory) / 'decision.yaml'
            config.write_text(
                'goal_points:\n'
                '  - {name: center, x: 2.6}\n'
                '  - {name: spawn, x: 0.5}\n'
                'safety: {retry_delay_sec: 1.0}\n'
                'arbitration: {resume_delay_sec: 0.05}\n'
                'localization: {check_ready: true, require_verified_start: true}\n',
                encoding='utf-8',
            )
            # 决策还没启动时发出的心跳，不能留到下一次用。
            ready.publish(Bool(data=True))
            process = subprocess.Popen([
                str(executable), '--ros-args', '-r', '__ns:=' + namespace,
                '-p', 'config_file:=' + str(config),
            ])
            try:
                publishers = (tf, game, ready, hp, max_hp)
                assert reached(lambda: all(pub.get_subscription_count() for pub in publishers), 10)
                transform = TransformStamped()
                transform.header.stamp = node.get_clock().now().to_msg()
                transform.header.frame_id = 'map'
                transform.child_frame_id = 'odom'
                transform.transform.rotation.w = 1.0
                tf.publish(TFMessage(transforms=[transform]))
                game.publish(UInt8(data=4))
                assert not reached(lambda: bool(requests), 1.5), 'TF alone released a match goal'

                # 自动目标还在等定位时，人工发点仍然可用。
                assert manual.wait_for_server(timeout_sec=5.0)
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'
                goal.pose.pose.position.x = manual_x
                goal.pose.pose.orientation.w = 1.0
                response = manual.send_goal_async(goal)
                assert reached(response.done, 5)
                assert response.result().accepted
                result = response.result().get_result_async()
                assert reached(result.done, 5)
                assert completed == [manual_x]

                # 裁判只发过一次开赛信号，定位通过后应该直接发点。
                ready.publish(Bool(data=True))
                assert reached(lambda: center_x in requests, 2)
                ready.publish(Bool(data=False))
                assert not reached(lambda: requests.count(center_x) > 1, 2.2), 'Retry bypassed false'
                ready.publish(Bool(data=True))
                assert reached(lambda: center_x in completed, 3)
                ready.publish(Bool(data=False))
                ready.publish(Bool(data=True))
                game.publish(UInt8(data=4))
                assert not reached(lambda: requests.count(center_x) > 2, 1.2), 'Duplicate match goal'
                assert requests == [manual_x, center_x, center_x]
                assert completed == [manual_x, center_x]
                # 首个目标已被接受，后续返航无需再等出生点校验。
                ready.publish(Bool(data=False))
                hp.publish(Int32(data=10))
                max_hp.publish(Int32(data=100))
                assert reached(lambda: spawn_x in completed, 3)
                assert process.poll() is None
            finally:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
    finally:
        manual.destroy()
        server.destroy()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
