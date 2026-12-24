"""Task 10 — ros/conversions.py (cần môi trường ROS 2; tự bỏ qua nếu chưa source ROS)"""
import numpy as np
import pytest

pytest.importorskip("rclpy")
from builtin_interfaces.msg import Time  # noqa: E402
from sensor_msgs.msg import LaserScan, PointCloud2, PointField  # noqa: E402
from sensor_msgs_py import point_cloud2 as pc2  # noqa: E402
from std_msgs.msg import Header  # noqa: E402

from camera3d_docking.core import geometry as g  # noqa: E402
from camera3d_docking.ros import conversions as cv  # noqa: E402


def test_pc2_roundtrip():
    P = np.random.default_rng(0).normal(size=(50, 3)).astype(np.float32)
    msg = cv.xyz_to_pointcloud2(P, "cam", Time(sec=1))
    assert msg.header.frame_id == "cam" and msg.width * msg.height == 50
    assert np.allclose(cv.pointcloud2_to_xyz(msg), P)


def test_pc2_organized_stride():
    H, W = 4, 6
    grid = np.arange(H * W * 3, dtype=np.float32).reshape(H, W, 3)
    msg = cv.xyz_to_pointcloud2(grid, "cam", Time(), organized=True)
    assert (msg.height, msg.width) == (H, W)
    out = cv.pointcloud2_to_xyz(msg, stride=2)
    assert np.allclose(out, grid[::2, ::2].reshape(-1, 3))


def test_pc2_skips_nan():
    P = np.array([[1, 2, 3], [np.nan, 0, 0], [4, 5, 6]], dtype=np.float32)
    assert cv.pointcloud2_to_xyz(cv.xyz_to_pointcloud2(P, "c", Time())).shape == (2, 3)


def test_pc2_xyzrgb_padding():
    fields = [PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
              PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
              PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
              PointField(name="rgb", offset=16, datatype=PointField.FLOAT32, count=1)]
    pts = [(1.0, 2.0, 3.0, 0.5), (4.0, 5.0, 6.0, 0.25)]
    msg = pc2.create_cloud(Header(frame_id="c"), fields, pts)
    msg.point_step = 32  # có padding
    raw = np.zeros((2, 32), dtype=np.uint8)
    for i, p in enumerate(pts):
        raw[i, :12] = np.frombuffer(np.array(p[:3], np.float32).tobytes(), np.uint8)
    msg.data = raw.tobytes()
    msg.row_step = 64
    assert np.allclose(cv.pointcloud2_to_xyz(msg), [[1, 2, 3], [4, 5, 6]])


def lidar_cloud(P, stamp, **extra):
    """PointCloud2 như driver lidar: x, y, z rồi các trường riêng của từng hãng."""
    codes = {"f4": PointField.FLOAT32, "u4": PointField.UINT32, "f8": PointField.FLOAT64}
    kinds = [(n, "f4") for n in "xyz"] + [(n, np.asarray(v).dtype.str[1:]) for n, v in extra.items()]
    data = np.zeros(len(P), dtype=np.dtype(kinds))
    for k, n in enumerate("xyz"):
        data[n] = np.asarray(P)[:, k]
    for n, v in extra.items():
        data[n] = v
    msg = PointCloud2(header=Header(frame_id="laser", stamp=stamp), height=1, width=len(P), is_bigendian=False)
    msg.fields = [PointField(name=n, offset=data.dtype.fields[n][1], datatype=codes[k], count=1) for n, k in kinds]
    msg.point_step, msg.row_step, msg.data = data.dtype.itemsize, data.nbytes, data.tobytes()
    return msg


def test_lidar_cloud_keeps_the_time_of_every_point():
    """Điểm hỏng (NaN) bị bỏ thì giờ của nó cũng phải bỏ theo, nếu không mọi điểm sau nó bị gán nhầm giờ."""
    P = np.array([[1.0, 0.0, 0.0], [np.nan, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]])
    frame = cv.lidar_frame(lidar_cloud(P, Time(sec=1001, nanosec=500_000_000), intensity=np.ones(4, np.float32),
                                       timestamp=1001.5 + np.array([-0.1, -0.08, -0.04, 0.0])))
    assert frame.stamp == 1001.5 and not frame.planar
    np.testing.assert_allclose(frame.points, P[[0, 2, 3]])
    np.testing.assert_allclose(frame.times, [-0.1, -0.04, 0.0], atol=1e-6)
    assert cv.lidar_frame(lidar_cloud(P, Time(sec=1))).times is None               # driver không ghi giờ


def test_laser_scan_message_becomes_a_sweep():
    msg = LaserScan(header=Header(frame_id="laser", stamp=Time(sec=7)), angle_min=0.0, angle_max=4.71,
                    angle_increment=np.pi / 2, time_increment=0.01, scan_time=0.04, range_min=0.1, range_max=10.0,
                    ranges=[1.0, float("inf"), 2.0, 0.0])
    frame = cv.lidar_frame(msg)
    np.testing.assert_allclose(frame.points, [[1, 0, 0], [-2, 0, 0]], atol=1e-6)
    np.testing.assert_allclose(frame.times, [0.0, 0.02])
    assert frame.planar and frame.stamp == 7.0


def test_pose_roundtrip():
    T = g.T_from_xyz_rpy(1.0, -2.0, 0.5, 0.1, 0.2, -1.0)
    assert np.allclose(cv.pose_to_T(cv.T_to_pose(T)), T, atol=1e-9)
