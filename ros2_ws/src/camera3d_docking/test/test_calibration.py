"""core/calibration.py — tìm pose camera trên robot từ mặt sàn + một pallet đã đo vị trí."""
import math

import numpy as np
import pytest

from camera3d_docking.core import calibration as cal
from camera3d_docking.core import estimator as e
from camera3d_docking.core import geometry as g
from camera3d_docking.core import shapes as s
from camera3d_docking.core import synthetic as syn
from camera3d_docking.core import template as tp

PALLET = s.euro_pallet_boxes()


def _view(mount, obj, seed, extra=()):
    """Cloud quang học khi camera gắn đúng như ``mount`` nhìn pallet tại ``obj`` (x, y, yaw)."""
    return s.render_cloud(syn.default_camera(), mount.T_base_optical(),
                          s.place_boxes(PALLET, *obj) + list(extra), noise=s.DepthNoise(),
                          rng=np.random.default_rng(seed), min_range=0.2)


@pytest.fixture(scope="module")
def est():
    return e.DockPoseEstimator(tp.template_from_boxes(PALLET, "euro_pallet"))


@pytest.mark.parametrize("mount,obj", [
    (cal.Mount(0.25, 0.03, 0.32, 1.5, 12.0, -2.0), (1.6, 0.05, math.radians(3.0))),
    (cal.Mount(-0.40, 0.02, 0.28, -1.0, 8.0, 178.5), (-1.9, 0.0, math.pi)),     # camera sau, xe lùi vào
])
def test_calibrate_recovers_mount(est, mount, obj):
    clouds = [_view(mount, obj, seed) for seed in range(3)]
    m, std, skipped = cal.calibrate(clouds, est, obj)
    assert not skipped
    assert np.hypot(m.x - mount.x, m.y - mount.y) < 0.008 and abs(m.z - mount.z) < 0.003
    assert abs(m.roll_deg - mount.roll_deg) < 0.2 and abs(m.pitch_deg - mount.pitch_deg) < 0.2
    assert abs((m.yaw_deg - mount.yaw_deg + 180) % 360 - 180) < 0.3
    assert std[0] < 0.005 and std[5] < 0.3


def test_find_floor_ignores_bigger_wall():
    """Tường chiếm nhiều điểm hơn sàn: vẫn phải chọn đúng sàn."""
    mount = cal.Mount(0.0, 0.0, 0.30, 0.0, 5.0, 0.0)
    wall = [s.Box((1.2, 0.0, 1.5), (0.1, 6.0, 3.0))]
    P = _view(mount, (9.0, 0.0, 0.0), 0, extra=wall).reshape(-1, 3) @ g.R_LINK_FROM_OPTICAL.T
    roll, pitch, h = cal.find_floor(P)
    assert abs(h - 0.30) < 0.005 and abs(math.degrees(pitch) - 5.0) < 0.3 and abs(math.degrees(roll)) < 0.3
    only_wall = P[P[:, 0] > 1.0]
    only_wall = only_wall[only_wall[:, 2] > -0.2]
    assert cal.find_floor(only_wall) is None


def test_pose_from_corners():
    yaw = math.radians(5.0)
    c, si = math.cos(yaw), math.sin(yaw)
    left, right = (1.5 - 0.4 * si, 0.1 + 0.4 * c), (1.5 + 0.4 * si, 0.1 - 0.4 * c)
    assert cal.pose_from_corners(left, right) == pytest.approx((1.5, 0.1, yaw))


def test_mount_json_roundtrip_and_ros_command(tmp_path):
    m = cal.Mount(0.25, 0.01, 0.31, 0.5, 10.0, -1.0)
    m.save(tmp_path / "mount.json")
    assert cal.Mount.load(tmp_path / "mount.json") == m
    assert "--pitch 0.17453" in m.ros_command() and "--child-frame-id camera_link" in m.ros_command()
    assert np.allclose(cal.Mount(0.2, 0.0, 0.3, 0.0, 10.0).T_base_optical(),
                       s.camera_mount(0.2, 0.3, math.radians(10.0)))


@pytest.mark.parametrize("mount", [cal.Mount(0.25, -0.1, 0.4, 2.0, 20.0, -30.0),
                                   cal.Mount(0.0, 0.0, 0.06, 180.0, 0.0, 90.0)])
def test_mount_from_a_transform(mount):
    """TF của ROS -> Mount -> đúng lại ma trận đó, kể cả lidar treo ngược."""
    np.testing.assert_allclose(cal.Mount.from_T(mount.T_base_link()).T_base_link(), mount.T_base_link(), atol=1e-9)
