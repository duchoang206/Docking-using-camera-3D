"""Quét vật bằng camera thành mẫu: quét ở một chỗ, sau đó đo đúng góc ở chỗ khác."""
import math

import numpy as np
import pytest

from camera3d_docking.app import scan
from camera3d_docking.app.objects import DeclarationError
from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core import shapes as s
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.estimator import DockPoseEstimator, EstimatorParams, Status
from camera3d_docking.core.geometry import pose2d, transform_points
from camera3d_docking.core.stereo import StereoNoise

MOUNT = Mount(0.0, 0.0, 0.30, 0.0, 10.0, 0.0)


def frames(boxes, x, y, yaw, n=scan.FRAMES, extra=(), seed=0, mount=(0.0, 0.30, 10.0), **kw):
    cam = SyntheticCamera(x, y, yaw, frames=n, boxes=boxes, seed=seed, mount=mount, **kw)
    cam.extra = list(extra)
    return list(cam)


def block(depth, width, height):
    return [s.Box((depth / 2, 0.0, height / 2), (depth, width, height))]


def measure(template, boxes, x, y, yaw, seed):
    """Đo một khung bằng mẫu đã quét: (trạng thái, lệch vị trí m, góc đo được trong độ)."""
    est = DockPoseEstimator(template, EstimatorParams.for_object(template))
    f = frames(boxes, x, y, yaw, 1, seed=seed)[0]
    T = MOUNT.T_base_optical()
    P = f.cloud().reshape(-1, 3)
    det = est.process(transform_points(T, P[np.isfinite(P).all(axis=1)]), T[:3, 3])
    px, py, a = pose2d(det.T_base_obj) if det.T_base_obj is not None else (math.nan,) * 3
    return det, math.hypot(px - x, py - y), math.degrees(a)


OBJECTS = {"pallet": s.euro_pallet_boxes(), "thung": block(0.4, 0.6, 0.4), "thung nho": block(0.2, 0.3, 0.2),
           "tu": block(0.6, 0.8, 1.8),
           "ban": [s.Box((x, y, 0.36), (0.05, 0.05, 0.72)) for x in (0.025, 0.575) for y in (0.475, -0.475)]
           + [s.Box((0.3, 0.0, 0.735), (0.6, 1.0, 0.03))]}


@pytest.mark.parametrize("name", OBJECTS)
def test_scanned_object_is_then_measured_elsewhere(name):
    boxes = OBJECTS[name]
    t = scan.scan(frames(boxes, 1.4, 0.05, 6.0), MOUNT, name)            # lúc quét vật còn xoay 6°
    lo, hi = t.bounds
    assert hi[1] - lo[1] == pytest.approx(0.6 if name == "thung" else hi[1] - lo[1], abs=0.02)
    for k, (x, y, yaw) in enumerate([(1.7, -0.1, -12.0), (1.2, 0.1, 15.0), (2.0, 0.0, 0.0)]):
        det, off, angle = measure(t, boxes, x, y, yaw, 10 + k)
        assert det.status == Status.OK, (name, x, y, yaw, det.message)
        assert angle == pytest.approx(yaw, abs=1.2) and off < 0.02, (name, x, y, yaw, angle, off)


@pytest.mark.parametrize("pose", [(1.2, 0.0, 0.0), (1.5, -0.1, 4.0), (1.8, 0.1, -10.0)])
def test_pallet_can_be_scanned_from_any_usual_place(pose):
    """Mặt trên pallet nhìn gần như ngang: các hàng điểm cách nhau 4-7 cm, để nguyên thì mẫu bị thủng."""
    boxes = OBJECTS["pallet"]
    t = scan.scan(frames(boxes, *pose, 5), MOUNT, "pallet")
    for k, (x, y, yaw) in enumerate([(1.7, -0.1, -8.0), (2.1, 0.0, 0.0)]):
        det, off, angle = measure(t, boxes, x, y, yaw, 31 + k)
        assert det.status == Status.OK and off < 0.015 and angle == pytest.approx(yaw, abs=1.0), \
            (det.message, x, y, yaw, off, angle)
        assert det.quality["inlier_ratio"] > 0.85


@pytest.mark.parametrize("y, whole", [(0.35, False), (0.25, True)])
def test_object_partly_in_the_blind_strip_is_not_scanned_narrower(y, whole):
    """Camera stereo mù một dải ở mép trái ảnh. Quét thiếu 5 cm thì mẫu hẹp hơn thật, và sau đó lần nào đo cũng lệch."""
    quiet = StereoNoise(subpixel=0.02, fatten=0, holes=0.0)
    shot = frames(block(0.4, 1.0, 0.4), 0.9, y, 0.0, n=3, noise=quiet)
    if not whole:
        with pytest.raises(DeclarationError, match="tràn ra ngoài hình"):
            scan.scan(shot, MOUNT, "ban")
        return
    lo, hi = scan.scan(shot, MOUNT, "ban").bounds
    assert hi[1] - lo[1] == pytest.approx(1.0, abs=0.02)


@pytest.mark.parametrize("side", [-1, 1])
def test_object_partly_hidden_is_not_scanned_narrower(side):
    """Chân người đứng trước che mất 4 cm mép thùng lúc quét: mẫu hẹp hơn thật, và sau đó lần nào đo cũng lệch."""
    leg = s.Box((1.1, side * (0.26 * 1.1 / 1.4 + 0.1), 0.25), (0.02, 0.2, 0.5))
    with pytest.raises(DeclarationError, match="che mất"):
        scan.scan(frames(OBJECTS["thung"], 1.4, 0.0, 0.0, n=3, extra=[leg]), MOUNT, "thung")


def test_picks_the_object_in_the_middle_and_leaves_the_rest_out():
    around = [s.Box((2.6, 0.0, 1.0), (0.1, 5.0, 2.0)),                   # tường phía sau
              s.Box((1.6, 0.85, 0.5), (0.5, 0.5, 1.0)), s.Box((1.4, -0.80, 0.3), (0.4, 0.4, 0.6))]
    t = scan.scan(frames(block(0.4, 0.6, 0.4), 1.4, 0.0, 0.0, extra=around), MOUNT, "thung")
    lo, hi = t.bounds
    assert hi[1] - lo[1] == pytest.approx(0.6, abs=0.02) and hi[2] == pytest.approx(0.4, abs=0.02) and hi[0] < 0.45


def test_wrong_height_of_the_camera_is_corrected_from_the_floor():
    t = scan.scan(frames(OBJECTS["thung"], 1.4, 0.0, 0.0, mount=(0.0, 0.5, 20.0)), MOUNT, "thung")
    assert t.bounds[1][2] == pytest.approx(0.4, abs=0.015)


@pytest.mark.parametrize("words, make", [
    ("lùi", lambda: frames(block(0.4, 1.6, 0.5), 0.8, 0.0, 0.0)),        # tràn ra ngoài hình
    ("mép trên", lambda: frames(OBJECTS["ban"], 1.2, 0.0, 0.0)),         # chân trước chỉ nối với mặt bàn ở ngoài hình
    ("sàn", lambda: frames(block(0.4, 0.6, 0.4), 1.4, 0.0, 0.0, mount=(0.0, 1.5, -40.0))),
    ("Không thấy vật", lambda: frames([], 1.4, 0.0, 0.0)),
    ("tròn", lambda: frames([s.Box((0.15, 0.0, 0.4), (0.3 * math.cos(a), 0.3 * math.sin(a), 0.8), b)
                             for k in range(12) for a, b in [(math.pi / 24, k * math.pi / 12)]], 1.4, 0.0, 0.0))])
def test_says_why_an_object_cannot_be_scanned(words, make):
    with pytest.raises(DeclarationError, match=words):
        mount = None if words == "sàn" else MOUNT
        scan.scan(make(), mount, "x")
