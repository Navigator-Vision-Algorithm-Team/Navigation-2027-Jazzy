"""Verify the decision process against referee transitions and an isolated Nav2 double."""

from pathlib import Path
import subprocess
from time import monotonic
from uuid import uuid4

from ament_index_python.packages import get_package_prefix
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from std_msgs.msg import UInt8


def test_results_phase_cancels_and_does_not_retry(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    namespace = '/phase_test_' + uuid4().hex
    config = tmp_path / 'decision.yaml'
    config.write_text(
        'goal_points:\n'
        '  - {name: center, x: 2.6}\n'
        'localization: {check_ready: false}\n'
        'safety: {goal_timeout_sec: 15.0, retry_delay_sec: 0.2}\n',
        encoding='utf-8',
    )
    executable = Path(get_package_prefix('pb_nav_goal_decision')) / (
        'lib/pb_nav_goal_decision/goal_decision_node'
    )
    rclpy.init()
    node = rclpy.create_node('match_test', namespace=namespace)
    phase = node.create_publisher(UInt8, 'referee/game_progress', 10)
    requests, cancellations = [], []

    def accept(goal):
        requests.append(goal.pose.pose.position.x)
        return GoalResponse.ACCEPT

    def cancel(handle):
        cancellations.append(handle.goal_id)
        return CancelResponse.ACCEPT

    server = ActionServer(
        node, NavigateToPose, 'navigate_to_pose', lambda _: NavigateToPose.Result(),
        goal_callback=accept, cancel_callback=cancel, handle_accepted_callback=lambda _: None,
    )
    process = subprocess.Popen([
        str(executable), '--ros-args', '-r', '__ns:=' + namespace,
        '-p', 'config_file:=' + str(config),
    ])

    def spin_until(predicate, timeout):
        deadline = monotonic() + timeout
        while monotonic() < deadline and not predicate():
            assert process.poll() is None
            rclpy.spin_once(node, timeout_sec=0.05)
        return predicate()

    try:
        assert spin_until(lambda: phase.get_subscription_count() > 0, 8)
        phase.publish(UInt8(data=5))
        assert not spin_until(lambda: bool(requests), 1.2)
        phase.publish(UInt8(data=4))
        assert spin_until(lambda: requests == [2.6], 5)
        phase.publish(UInt8(data=5))
        assert spin_until(lambda: bool(cancellations), 3)
        assert not spin_until(lambda: len(requests) > 1, 1.2)
    finally:
        process.terminate()
        process.wait(timeout=5)
        server.destroy()
        node.destroy_node()
        rclpy.shutdown()
