"""单独开一组模拟 IPC 服务，检查关节反馈、速度转发和失效停车。"""

import os
import subprocess
from time import monotonic
from uuid import uuid4

import pytest
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32, UInt8


@pytest.mark.parametrize(
    'schema,enabled,ipc_yaw',
    [(3, False, True), (3, True, False), (3, True, True), (2, True, True)],
)
def test_bridge(schema, enabled, ipc_yaw, monkeypatch):
    expect_ready = schema == 3
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    suffix = uuid4().hex
    namespace = '/relay_test_' + suffix
    prefix = 'relay_test_' + suffix
    peer_args = [os.environ['IPC_PEER'], prefix, str(schema)]
    if enabled and ipc_yaw:
        peer_args.append('slow_imu')
    peer = subprocess.Popen(
        peer_args, stdout=subprocess.PIPE, text=True
    )
    bridge = None
    rclpy.init()
    node = rclpy.create_node('observer', namespace=namespace)
    ready, phase, hp, yaw = [], [], [], []
    node.create_subscription(Bool, 'info_relay/transport_ready', lambda m: ready.append(m.data), 10)
    node.create_subscription(
        UInt8, 'info_relay/referee/game_progress', lambda m: phase.append(m.data), 10
    )
    node.create_subscription(Int32, 'info_relay/referee/current_hp', lambda m: hp.append(m.data), 10)
    node.create_subscription(JointState, 'info_relay/gimbal_joint_state', yaw.append, 10)
    joints = node.create_publisher(JointState, 'serial/gimbal_joint_state', 10)
    velocity = node.create_publisher(Twist, 'cmd_vel', 1)
    try:
        bridge = subprocess.Popen([
            os.environ['BRIDGE_EXE'], '--ros-args', '-r', '__ns:=' + namespace,
            '-p', 'relay_prefix:=' + prefix, '-p', 'enable_motion:=' + str(enabled).lower(),
            '-p', 'read_gimbal_from_info_relay:=' + str(ipc_yaw).lower()
        ])
        end = monotonic() + 3.5
        while monotonic() < end:
            assert peer.poll() is None and bridge.poll() is None
            if joints.get_subscription_count():
                joint = JointState(name=['gimbal_yaw_joint'], position=[0.0])
                joint.header.stamp = node.get_clock().now().to_msg()
                joints.publish(joint)
            if velocity.get_subscription_count():
                command = Twist()
                if ipc_yaw:
                    command.linear.x = 0.3
                    command.linear.y = -0.4
                    command.angular.z = 1.0
                velocity.publish(command)
            rclpy.spin_once(node, timeout_sec=0.04)
        assert ready and any(ready) == expect_ready
        if expect_ready:
            assert phase and set(phase) == {5}
            assert hp and set(hp) == {0}
        else:
            assert not phase and not hp
        if expect_ready and ipc_yaw:
            assert len(yaw) > 10
            observed = []
            for m in yaw:
                assert m.name == ['gimbal_yaw_joint']
                assert m.header.stamp.sec > 0 and len(m.position) == 1
                observed.append(round(m.position[0], 2))
            assert set(observed) == {0.25, -0.4}
            count_after_feedback_stopped = len(yaw)
            end = monotonic() + 0.3
            while monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            assert len(yaw) == count_after_feedback_stopped
        else:
            assert not yaw
    finally:
        if bridge:
            bridge.terminate()
            bridge.wait(timeout=5)
        peer.terminate()
        log, _ = peer.communicate(timeout=5)
        node.destroy_node()
        rclpy.shutdown()

    zeros = [int(line.split()[1]) for line in log.splitlines() if line.startswith('zero ')]
    velocities = [line.split()[1:] for line in log.splitlines() if line.startswith('velocity ')]
    if expect_ready and enabled and ipc_yaw:
        assert velocities, 'No ROS command reached IPC with IPC-derived joint feedback'
        first_motion = int(velocities[0][0])
        assert not [seq for seq in zeros if first_motion < seq < 79], (
            'The higher-rate chassis snapshots must not reset the command gate between IMU samples'
        )
        for seq, vx, vy, wz in velocities:
            assert int(seq) <= 82, 'Kept sending motion after the chassis was disabled'
            assert [float(vx), float(vy), float(wz)] == pytest.approx([0.3, -0.4, 1.0])
        assert any(seq >= 80 for seq in zeros), 'Failed to zero after chassis feedback disabled it'
    elif expect_ready and enabled:
        assert len(zeros) > 2, 'The startup zero alone does not prove ROS cmd_vel forwarding'
        assert not velocities
    else:
        assert not zeros and not velocities
