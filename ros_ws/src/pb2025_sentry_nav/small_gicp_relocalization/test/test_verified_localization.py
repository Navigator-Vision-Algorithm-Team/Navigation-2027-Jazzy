"""用两面已标定的墙，检查里程计原点有偏移时能否正确定位。"""

import os
import subprocess
import time
import uuid

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Bool, Header
from tf2_msgs.msg import TFMessage


def test_waits_for_two_structures_and_expires_without_scans(tmp_path):
    # 两路 TF 都放进测试自己的命名空间，避免干扰实车。
    ns = "/birth_test_" + uuid.uuid4().hex
    wall_x = [(2.0, i / 10, j / 10) for i in range(-10, 11) for j in range(1, 11)]
    wall_y = [(i / 10, 2.0, j / 10) for i in range(-10, 11) for j in range(1, 11)]
    points = wall_x + wall_y
    pcd = tmp_path / "arena.pcd"
    pcd.write_text(
        "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n"
        + "".join(f"{x - 4} {y} {z}\n" for x, y, z in points)
    )
    (tmp_path / "arena.pcd.birth.yaml").write_text(
        "pcd: arena.pcd\nmap_from_pcd: {translation: [4, 0, 0], quaternion_xyzw: [0, 0, 0, 1]}\n"
        "birth_pose: [1, 0, 0]\nstructures:\n"
        "- {name: east, min: [1.7, -1.2, 0], max: [2.3, 1.2, 1.2]}\n"
        "- {name: north, min: [-1.2, 1.7, 0], max: [1.2, 2.3, 1.2]}\n"
    )
    package = "small_gicp_relocalization"
    exe = os.path.join(get_package_prefix(package), "lib", package, package + "_node")
    proc = subprocess.Popen([
        exe, "--ros-args", "-r", "__ns:=" + ns, "-r", "/tf:=tf", "-r", "/tf_static:=tf_static",
        "-p", "use_known_start:=true", "-p", "base_frame:=base_footprint",
        "-p", "lidar_frame:=front_mid360", "-p", "global_leaf_size:=0.06",
        "-p", "registered_leaf_size:=0.06", "-p", "auto_initialize_min_scans:=2",
        "-p", "prior_pcd_file:=" + str(pcd),
    ])
    rclpy.init()
    node = rclpy.create_node("test_observer", namespace=ns)
    try:
        static_pub = node.create_publisher(
            TFMessage, "tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        transforms = []
        for parent, child, x in [("odom", "base_footprint", 3.0), ("base_footprint", "front_mid360", 0.2)]:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = parent, child
            tf.transform.translation.x = x
            tf.transform.rotation.w = 1.0
            transforms.append(tf)
        static_pub.publish(TFMessage(transforms=transforms))
        scan_pub = node.create_publisher(PointCloud2, "registered_scan", 10)
        status, offsets = [], []
        node.create_subscription(Bool, "localization/ready", lambda m: status.append(m.data), 10)
        node.create_subscription(TFMessage, "tf", lambda m: offsets.extend(
            t.transform.translation.x for t in m.transforms if t.header.frame_id == "map"
        ), 10)

        def pump(seconds, cloud=None, until=lambda: False):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not until():
                assert proc.poll() is None
                if cloud is not None:
                    header = Header(frame_id="odom", stamp=node.get_clock().now().to_msg())
                    scan_pub.publish(create_cloud_xyz32(header, [(x + 2, y, z) for x, y, z in cloud]))
                rclpy.spin_once(node, timeout_sec=0.03)
                time.sleep(0.04)

        pump(6, until=lambda: bool(status) and scan_pub.get_subscription_count() > 0)
        assert status and not any(status)
        pump(3, wall_x)
        assert not any(status) and not offsets
        pump(10, points, until=lambda: any(status) and bool(offsets))
        assert any(status) and offsets[-1] == pytest.approx(-2.0, abs=0.05)
        pump(5, until=lambda: not status[-1])
        assert not status[-1]
    finally:
        node.destroy_node()
        rclpy.shutdown()
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
