"""Node pose_estimator nhận lidar 3D (PointCloud2) và lidar 2D (LaserScan) lúc robot đang chạy; cần ROS 2."""
import json
import math
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import LaserScan, PointCloud2  # noqa: E402
from std_msgs.msg import Header, String  # noqa: E402
from test_conversions import lidar_cloud  # noqa: E402
from test_estimator_node import _tf, tpl_path  # noqa: E402,F401
from test_lidar import MOUNTS, ROOM_AHEAD, front_of, path  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402

from camera3d_docking.core import geometry as g  # noqa: E402
from camera3d_docking.core import lidar, shapes as s  # noqa: E402
from camera3d_docking.core.calibration import Mount  # noqa: E402
from camera3d_docking.ros import conversions as cv  # noqa: E402
from camera3d_docking.ros.pose_estimator import PoseEstimatorNode  # noqa: E402

TRUTH = (2.2, 0.1, math.radians(5.0))
LOW = Mount(0.25, 0.1, 0.06, 0.0, 0.0, 30.0)                 # lidar 2D gắn lệch và xoay: TF phải được dùng đúng


@pytest.fixture(autouse=True)
def ros_ctx():
    rclpy.init()
    yield
    rclpy.shutdown()


def stamp_of(t):
    return Time(nanoseconds=round(t * 1e9)).to_msg()


def message(frame, beams, start):
    """Vòng quét của lidar ảo -> đúng loại message mà driver của lidar đó phát."""
    if not frame.planar:
        return lidar_cloud(frame.points, stamp_of(start + frame.stamp), time=frame.times.astype(np.float32))
    half, step = math.radians(beams.azimuth_range / 2), math.radians(beams.azimuth_step)
    n, r = round(2 * half / step), np.linalg.norm(frame.points, axis=1)
    ranges = np.full(n, np.inf, np.float32)
    ranges[np.round((np.arctan2(frame.points[:, 1], frame.points[:, 0]) + half) / step).astype(int) % n] = r
    dt = beams.period / 360.0 * beams.azimuth_step
    return LaserScan(header=Header(frame_id="laser", stamp=stamp_of(start + frame.stamp - n * dt)), angle_min=-half,
                     angle_max=half, angle_increment=step, time_increment=dt, scan_time=beams.period, range_min=0.1,
                     range_max=30.0, ranges=[float(v) for v in ranges])


class Drive:
    """Robot vừa chạy vừa quét. Mọi thứ đã xảy ra 4 giây trước: TF của cả đoạn đường có sẵn nên không phụ thuộc máy
    chạy bài kiểm tra nhanh hay chậm."""

    def __init__(self, template, kind, mount, speed=0.3, turn_deg=15.0, sweeps=12, **params):
        over = {"template_path": template, "max_rate_hz": 1e6, "sensor": kind, **params}
        self.node = PoseEstimatorNode(parameter_overrides=[Parameter(k, value=v) for k, v in over.items()])
        self.helper, self.kind = rclpy.create_node("test_helper"), kind
        self.beams, self.start = front_of(kind), self.helper.get_clock().now().nanoseconds * 1e-9 - 4.0
        self.poses, self.states = [], []
        self.helper.create_subscription(PoseStamped, "detected_dock_pose", self.poses.append, 10)
        self.helper.create_subscription(String, "/pose_estimator/status",
                                        lambda m: self.states.append(json.loads(m.data)), 10)
        self.pub = self.helper.create_publisher(LaserScan if self.beams.planar else PointCloud2,
                                                "scan" if self.beams.planar else "points", 10)
        self.fixed, moving = StaticTransformBroadcaster(self.helper), TransformBroadcaster(self.helper)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.ex.add_node(self.helper)
        self.bolt_on(mount)
        truth = path(speed, turn_deg)
        moving.sendTransform([_tf("odom", "base_link", g.T_from_xyz_yaw(*truth.at(t)[:2], 0.0, truth.at(t)[2]),
                                  stamp_of(self.start + t)) for t in np.arange(-0.2, 0.1 * sweeps + 0.2, 0.02)])
        scene, rng = s.place_boxes(s.euro_pallet_boxes(), *TRUTH) + ROOM_AHEAD, np.random.default_rng(3)
        self.sweeps = [lidar.simulate(self.beams, mount, scene, 0.1 * k, truth, rng) for k in range(sweeps)]

    def bolt_on(self, mount):
        self.fixed.sendTransform([_tf("base_link", "laser", mount.T_base_link(), stamp_of(self.start))])
        self.spin(0.3)

    def spin(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            self.ex.spin_once(timeout_sec=0.02)

    def run(self, sweeps=None):
        for frame in self.sweeps if sweeps is None else sweeps:
            n = len(self.states)
            self.pub.publish(message(frame, self.beams, self.start))
            self.spin(10.0, until=lambda: len(self.states) > n)
            assert len(self.states) > n, "node không trả lời vòng quét này"
        return [d["status"] for d in self.states]

    def error(self):
        """Sai số của pose đã phát: (mm, độ)."""
        x, y, yaw = g.pose2d(cv.pose_to_T(self.poses[-1].pose))
        return 1000 * math.hypot(x - TRUTH[0], y - TRUTH[1]), abs(math.degrees(yaw - TRUTH[2]))

    def close(self):
        self.ex.shutdown()
        self.node.destroy_node()
        self.helper.destroy_node()


@pytest.mark.parametrize("kind, mount", [("3d-32", MOUNTS["3d-32"]), ("livox", MOUNTS["livox"]), ("2d", LOW)])
def test_node_measures_with_a_lidar_while_driving(tpl_path, kind, mount):  # noqa: F811
    d = Drive(tpl_path, kind, mount)
    try:
        states = d.run()
        assert states.count("OK") >= 9, d.states
        mm, deg = d.error()
        assert mm < 12.0 and deg < 0.8, (mm, deg)
        assert d.states[-1]["lidar"] == {"sweeps": 10, "deskewed": True}
    finally:
        d.close()


def test_node_says_when_a_flat_lidar_passes_over_the_object(tpl_path):  # noqa: F811
    d = Drive(tpl_path, "2d", Mount(0.25, 0.0, 0.40, 0.0, 0.0, 0.0), sweeps=2)
    try:
        assert d.run() == ["SETUP_ERROR"] * 2 and "độ cao" in d.states[-1]["message"]
        assert not d.poses
    finally:
        d.close()


def test_node_follows_a_corrected_mounting(tpl_path):  # noqa: F811
    """Sửa TF của lidar khi node đang chạy (đang chỉnh máy): không được dùng tiếp vị trí lắp cũ."""
    right = MOUNTS["3d-32"]
    d = Drive(tpl_path, "3d-32", right)
    try:
        d.bolt_on(Mount(right.x, right.y, right.z, 0.0, 0.0, 6.0))
        d.run(d.sweeps[:2])
        d.bolt_on(right)
        d.node.kf.reset()
        d.run(d.sweeps[2:])
        mm, deg = d.error()
        assert mm < 12.0 and deg < 0.8, (mm, deg)
    finally:
        d.close()


def test_node_refuses_an_unknown_sensor(tpl_path):  # noqa: F811
    with pytest.raises(ValueError, match="3d-16"):
        PoseEstimatorNode(parameter_overrides=[Parameter("template_path", value=tpl_path),
                                               Parameter("sensor", value="vlp99")])
