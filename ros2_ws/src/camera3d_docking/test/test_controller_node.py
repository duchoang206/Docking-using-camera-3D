"""Task 12 — node docking_controller (tích hợp rclpy; cần ROS 2)"""
import math
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, Vector3Stamped  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

from camera3d_docking.ros.docking_controller import DockingControllerNode  # noqa: E402


@pytest.fixture(scope="module", autouse=True)
def ros_ctx():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_controller_node_drives_towards_pose():
    node = DockingControllerNode()
    helper = rclpy.create_node("ctrl_test_helper")
    cmds, states = [], []
    helper.create_subscription(Twist, "cmd_vel", cmds.append, 10)
    helper.create_subscription(String, "docking_controller/state", lambda m: states.append(m.data),
                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pose_pub = helper.create_publisher(PoseStamped, "detected_dock_pose", 10)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "odom", "base_link"
    tf.transform.rotation.w = 1.0
    StaticTransformBroadcaster(helper).sendTransform(tf)
    client = helper.create_client(Trigger, "docking_controller/start")
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)
    try:
        def publish_pose():
            m = PoseStamped()
            m.header.frame_id = "odom"
            m.header.stamp = helper.get_clock().now().to_msg()
            m.pose.position.x = 1.4            # mặt vật cách 1.4 m; đích = 1.4 + dock_offset_x
            m.pose.orientation.w = 1.0
            pose_pub.publish(m)

        assert client.wait_for_service(timeout_sec=5.0)
        publish_pose()
        fut = client.call_async(Trigger.Request())
        end = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < end:
            ex.spin_once(timeout_sec=0.02)
        assert fut.done() and fut.result().success
        end = time.monotonic() + 1.5
        nxt = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= nxt:
                publish_pose()
                nxt = time.monotonic() + 0.1
            ex.spin_once(timeout_sec=0.02)
        assert any(c.linear.x > 0.05 for c in cmds), "robot không được lệnh tiến"
        assert states and states[-1].startswith("APPROACH")
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()


def test_controller_publishes_coordinates_and_drives_with_pid():
    """~/path_error và ~/staging_pose có ngay khi thấy vật, chưa cần ~/start; sau đó PID lái."""
    node = DockingControllerNode(parameter_overrides=[
        Parameter("controller", value="pid"), Parameter("staging_distance", value=1.2)])
    helper = rclpy.create_node("ctrl_pid_helper")
    cmds, errors, staging = [], [], []
    helper.create_subscription(Twist, "cmd_vel", cmds.append, 10)
    helper.create_subscription(Vector3Stamped, "docking_controller/path_error", errors.append, 10)
    helper.create_subscription(PoseStamped, "docking_controller/staging_pose", staging.append, 10)
    pose_pub = helper.create_publisher(PoseStamped, "detected_dock_pose", 10)
    tf = TransformStamped()                    # robot đứng ở (0, 0.2) trong odom, quay trái 10°
    tf.header.frame_id, tf.child_frame_id = "odom", "base_link"
    tf.transform.translation.y = 0.2
    tf.transform.rotation.z, tf.transform.rotation.w = math.sin(math.radians(5)), math.cos(math.radians(5))
    StaticTransformBroadcaster(helper).sendTransform(tf)
    client = helper.create_client(Trigger, "docking_controller/start")
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(helper)

    def spin(seconds, until=lambda: False):
        end, nxt = time.monotonic() + seconds, 0.0
        while time.monotonic() < end and not until():
            if time.monotonic() >= nxt:
                m = PoseStamped()
                m.header.frame_id = "odom"
                m.header.stamp = helper.get_clock().now().to_msg()
                m.pose.position.x = 2.0        # mặt vật ở x = 2; đích = 2 + dock_offset_x
                m.pose.orientation.w = 1.0
                pose_pub.publish(m)
                nxt = time.monotonic() + 0.1
            ex.spin_once(timeout_sec=0.02)

    try:
        spin(5.0, until=lambda: errors and staging)
        e, s = errors[-1].vector, staging[-1]
        assert (e.x, e.y) == pytest.approx((1.65, 0.2), abs=1e-3)
        assert math.degrees(e.z) == pytest.approx(10.0, abs=0.01)
        assert errors[-1].header.frame_id == "base_link"
        assert s.header.frame_id == "odom" and s.pose.position.x == pytest.approx(0.8, abs=1e-6)
        assert not cmds                        # chưa ~/start: không được lái
        assert client.wait_for_service(timeout_sec=5.0)
        fut = client.call_async(Trigger.Request())
        spin(1.5)
        assert fut.done() and fut.result().success
        assert cmds[-1].linear.x > 0.0 and cmds[-1].angular.z < -0.1       # đứng lệch trái -> rẽ phải
    finally:
        ex.shutdown()
        node.destroy_node()
        helper.destroy_node()
