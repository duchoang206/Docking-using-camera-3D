"""core/stereo.py: nhiễu của camera stereo và bộ lọc của RealSense. Nhận dạng phải chịu được loại nhiễu này."""
import math

import numpy as np
import pytest

from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.estimator import DockPoseEstimator, EstimatorParams, Status
from camera3d_docking.core.geometry import T_from_xyz_yaw, pose2d
from camera3d_docking.core.pipeline import DockingPipeline
from camera3d_docking.core.registration import IcpResult
from camera3d_docking.core.shapes import Box
from camera3d_docking.core.stereo import LEVELS, StereoNoise, realsense_filters
from camera3d_docking.core.template import Template, resolve_template, template_from_boxes

FX = 446.8                                                  # D435 ở 848x480
B = 0.050


def wall(z=2.0, shape=(240, 424)):
    return np.full(shape, z, dtype=np.float32)


def test_flat_wall_gets_the_declared_disparity_noise():
    n = StereoNoise(subpixel=0.10, fatten=0, holes=0.0)
    D = n.apply(wall(), FX, np.random.default_rng(0))
    ok = D > 0
    assert ok[:, 30:].mean() > 0.99
    assert np.std(FX * B / D[ok]) == pytest.approx(0.10, rel=0.15)


def test_strip_left_of_a_near_object_has_no_depth():
    """Ống kính phải bị vật gần che: dải mù rộng bằng hiệu disparity."""
    Z = wall(3.0)
    Z[:, 200:300] = 1.0
    D = StereoNoise(subpixel=0.0, fatten=0, holes=0.0).apply(Z, FX, np.random.default_rng(0))
    width = FX * B / 1.0 - FX * B / 3.0
    assert (D[120, 100:200] == 0).sum() == pytest.approx(width, abs=2) and (D[120, 210:290] > 0).all()


def test_averaging_from_one_spot_keeps_the_still_part():
    n, rng = StereoNoise(subpixel=0.10, fatten=0, holes=0.0, still=0.5), np.random.default_rng(1)
    pattern = n.pattern((240, 424), rng)
    disp = np.mean([FX * B / np.maximum(n.apply(wall(), FX, rng, pattern), 0.1) for _ in range(20)], axis=0)[:, 40:]
    assert np.std(disp) == pytest.approx(0.10 * np.sqrt(0.5 + 0.5 / 20), rel=0.2)


def test_filters_halve_the_image_and_keep_holes():
    Z = wall()
    Z[100:140, 100:140] = 0.0
    D = realsense_filters(Z, FX)
    assert D.shape == (120, 212) and (D[52:68, 52:68] == 0).all() and D[10, 10] == pytest.approx(2.0, abs=1e-4)


def test_filters_match_librealsense():
    """So với bộ lọc thật của Intel, chạy trong software_device (không cần camera)."""
    rs = pytest.importorskip("pyrealsense2")
    rng = np.random.default_rng(2)
    Z = np.full((480, 848), 3.0, dtype=np.float32)
    Z[200:400, 250:600] = 1.4
    raw = StereoNoise().apply(Z, FX, rng)
    sensor = rs.software_device().add_sensor("Stereo Module")
    k = rs.intrinsics()
    k.width, k.height, k.fx, k.fy, k.ppx, k.ppy = 848, 480, FX, FX, 423.5, 239.5
    k.model, k.coeffs = rs.distortion.none, [0.0] * 5
    s = rs.video_stream()
    s.type, s.index, s.uid, s.width, s.height, s.fps, s.bpp, s.fmt, s.intrinsics = (
        rs.stream.depth, 0, 0, 848, 480, 30, 2, rs.format.z16, k)
    profile = sensor.add_video_stream(s)
    sensor.add_read_only_option(rs.option.depth_units, 0.001)
    sensor.add_read_only_option(rs.option.stereo_baseline, 1000 * B)
    queue = rs.frame_queue(1)
    sensor.open(profile)
    sensor.start(queue)
    f = rs.software_video_frame()
    f.pixels = np.round(1000 * raw).astype(np.uint16)
    f.stride, f.bpp, f.timestamp, f.domain, f.frame_number, f.profile, f.depth_units = (
        2 * 848, 2, 0.0, rs.timestamp_domain.hardware_clock, 1, profile.as_video_stream_profile(), 0.001)
    sensor.on_video_frame(f)
    d = queue.wait_for_frame(2000).as_depth_frame()
    for flt in (rs.decimation_filter(2.0), rs.disparity_transform(True), rs.spatial_filter(), rs.disparity_transform(False)):
        d = flt.process(d)
    real = np.asanyarray(d.as_depth_frame().get_data()) * 0.001
    mine = realsense_filters(raw, FX)
    both = (real > 0) & (mine > 0)
    assert both.mean() > 0.98 * (real > 0).mean()
    assert np.percentile(np.abs(real - mine)[both], 95) < 0.002


# ---------------------------------------------------------------- camera ảo dùng loại nhiễu này
GOOD = LEVELS["good"]


@pytest.fixture(scope="module")
def pallet():
    return Template.load(resolve_template("euro_pallet.npz"))


def test_camera_like_d435_gives_the_same_picture_size_and_the_right_depth():
    cam = SyntheticCamera(1.2, 0.0, 0.0, noise=GOOD, seed=3)
    a, b = cam.read(), cam.read()
    assert a.depth.shape == (240, 424) and a.rays.shape == (240, 424, 2)
    clean = SyntheticCamera(1.2, 0.0, 0.0, noise=None).read()
    both = (a.depth > 0) & (clean.depth > 0) & (clean.depth < 2.0)
    assert both.mean() > 0.3 and np.median(np.abs(a.depth - clean.depth)[both]) < 0.008
    assert not np.array_equal(a.depth, b.depth)                    # mỗi khung nhiễu một khác...
    d = [(f.depth - clean.depth)[both & (b.depth > 0)] for f in (a, b)]
    assert np.corrcoef(*d)[0, 1] > 0.3                              # ...nhưng có phần đứng yên


def test_camera_like_d435_sees_the_scene_from_where_the_robot_is():
    cam = SyntheticCamera(2.0, 0.0, 0.0, noise=GOOD)
    far = np.median(cam.read().depth[110:130, 200:220])
    cam.robot_pose = (0.5, 0.0, 0.0)
    assert np.median(cam.read().depth[110:130, 200:220]) < far - 0.3


# ---------------------------------------------------------------- bám vật qua những khung nhiễu
@pytest.mark.parametrize("x, y, yaw, seed", [(1.63, 0.19, -9, 8), (1.67, -0.12, -21, 22), (2.16, 0.14, 16, 13)])
def test_one_noisy_frame_does_not_lose_a_tracked_pallet(pallet, x, y, yaw, seed):
    cam = SyntheticCamera(x, y, yaw, noise=GOOD, seed=seed)
    pipe = DockingPipeline(pallet, Mount(cam.cam_x, 0.0, cam.cam_h, 0.0, math.degrees(cam.cam_pitch), 0.0))
    got = [pipe.update(cam.read()) for _ in range(8)]
    assert [d.status for d in got] == [Status.OK] * 8, [d.message for d in got]
    assert max(abs(math.degrees(pose2d(d.T_base_obj)[2]) - yaw) for d in got) < 1.5


def test_a_noisy_frame_that_turns_the_object_is_still_refused(pallet):
    est = DockPoseEstimator(pallet)
    weak = IcpResult(T_from_xyz_yaw(1.5, 0.0, 0.0, math.radians(5.0)), observability=0.003, observability_mean=0.02)
    assert est._steady(weak, T_from_xyz_yaw(1.5, 0.0, 0.0, math.radians(3.5)))
    assert not est._steady(weak, T_from_xyz_yaw(1.5, 0.0, 0.0, 0.0))          # xoay 5° sau một khung hình
    assert not est._steady(weak, None)                                       # chưa bám được vật lần nào
    flat = IcpResult(weak.T_base_obj, observability=0.003, observability_mean=0.004)
    assert not est._steady(flat, weak.T_base_obj)                            # tường phẳng: phía nào cũng khớp


# ---------------------------------------------------------------- dải mù ở mép ảnh
CRATE = [Box((0.2, 0.0, 0.2), (0.4, 0.6, 0.4))]
QUIET = StereoNoise(subpixel=0.02, fatten=0, holes=0.0)     # gần như chỉ còn dải mù, để thấy riêng ảnh hưởng của nó


def crate_seen(x, y, **kw):
    cam = SyntheticCamera(x, y, 0.0, boxes=CRATE, noise=QUIET, **kw)
    t = template_from_boxes(CRATE, "thung")
    return cam, DockingPipeline(t, Mount(cam.cam_x, 0.0, cam.cam_h, 0.0, math.degrees(cam.cam_pitch), 0.0),
                                params=EstimatorParams.for_object(t))


@pytest.mark.parametrize("gap", [0.36, 0.34, 0.325])
def test_box_cut_by_the_blind_strip_is_not_followed_sideways(gap):
    """Vật càng gần thì dải mù bên trái ảnh càng rộng. Nó che mất vài cm của thùng, còn chỗ bị che không phải mép thùng:
    từng báo lệch ngang sai dần tới 2 cm ngay trước khi xe dừng."""
    cam, pipe = crate_seen(0.25 + 0.7, 0.0)
    assert pipe.update(cam.read(), (0.0, 0.0, 0.0)).status == Status.OK
    cam.robot_pose = here = (0.7 - gap, 0.0, 0.0)
    det = pipe.update(cam.read(), here)
    assert det.status != Status.OK or abs(pose2d(det.T_base_obj)[1]) < 0.004, pose2d(det.T_base_obj)


@pytest.mark.parametrize("y", [0.89, 0.91, 0.93])
def test_box_cut_by_the_blind_strip_is_not_measured_off_centre(y):
    cam, pipe = crate_seen(0.25 + 1.3, y)
    det = pipe.update(cam.read())
    assert det.status != Status.OK or abs(pose2d(det.T_base_obj)[1] - y) < 0.006, pose2d(det.T_base_obj)


def test_box_near_the_image_border_but_whole_is_still_measured():
    cam, pipe = crate_seen(0.25 + 1.3, 0.80)
    det = pipe.update(cam.read())
    assert det.status == Status.OK, det.message
    assert pose2d(det.T_base_obj)[1] == pytest.approx(0.80, abs=0.006)
