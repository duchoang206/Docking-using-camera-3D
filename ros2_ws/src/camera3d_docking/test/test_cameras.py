"""core/depth.py + cameras/ — từ ảnh depth của camera bất kỳ tới đám mây điểm."""
import time

import numpy as np
import pytest

from camera3d_docking.cameras import CameraError, open_camera
from camera3d_docking.cameras.virtual import SyntheticCamera, save_recording
from camera3d_docking.core import depth as dp
from camera3d_docking.core import estimator as e
from camera3d_docking.core import geometry as g
from camera3d_docking.core import shapes as s
from camera3d_docking.core import template as tp


def test_cloud_is_z_times_ray_and_drops_invalid():
    rays = dp.pixel_rays(4, 3, 100.0, 120.0, 1.5, 1.0)
    Z = np.full((3, 4), 2.0, np.float32)
    Z[0, 0], Z[1, 1], Z[2, 2] = 0.0, np.nan, 9.0          # không đo được / quá xa
    C = dp.DepthFrame(Z, rays, 0.0).cloud(max_range=6.0)
    assert np.allclose(C[2, 3], [2 * (3 - 1.5) / 100, 2 * (2 - 1.0) / 120, 2.0])
    assert np.isnan(C[0, 0]).all() and np.isnan(C[1, 1]).all() and np.isnan(C[2, 2]).all()
    assert np.isfinite(C).all(axis=-1).sum() == 9
    assert dp.DepthFrame(Z, rays, 0.0).cloud(stride=2).shape == (2, 2, 3)


def test_pixel_rays_undo_lens_distortion():
    """Méo kiểu OpenCV 8 hệ số (cỡ của camera ToF góc rộng): chiếu xuôi rồi đảo phải về chỗ cũ."""
    k1, k2, p1, p2, k3, k4, k5, k6 = dist = (0.45, 0.03, 1e-3, -8e-4, 0.002, 0.80, 0.10, 0.01)
    w, h, fx, fy, cx, cy = 320, 288, 252.0, 252.0, 160.3, 144.8
    x, y = dp.pixel_rays(w, h, fx, fy, cx, cy, dist).astype(float).transpose(2, 0, 1)
    r2 = x * x + y * y
    rad = (1 + k1 * r2 + k2 * r2**2 + k3 * r2**3) / (1 + k4 * r2 + k5 * r2**2 + k6 * r2**3)
    u = fx * (x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)) + cx
    v = fy * (y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y) + cy
    uu, vv = np.meshgrid(np.arange(w), np.arange(h))
    assert np.hypot(u - uu, v - vv).max() < 0.05          # pixel
    plain = dp.pixel_rays(w, h, fx, fy, cx, cy)
    assert np.abs(plain - np.dstack([x, y])).max() > 0.01   # bỏ qua méo thì sai > 1 cm ở 1 m


@pytest.mark.parametrize("dist", [(), (0.45, 0.03, 1e-3, -8e-4, 0.002, 0.80, 0.10, 0.01), (-0.12, 0.02, 1e-3, 1e-3)])
def test_view_knows_the_limits_of_the_whole_picture(dist):
    rays = dp.pixel_rays(320, 288, 252.0, 252.0, 160.3, 144.8, dist)
    v = dp.DepthFrame(np.zeros((288, 320), np.float32), rays, 0.0).view(np.eye(4))
    assert np.array_equal(v.lo, rays.min(axis=(0, 1))) and np.array_equal(v.hi, rays.max(axis=(0, 1)))


def test_synthetic_and_replay_cameras_give_same_cloud(tmp_path):
    with SyntheticCamera(frames=3, seed=1) as cam:
        frames = list(cam)
    assert [f.seq for f in frames] == [0, 1, 2]
    save_recording(tmp_path / "ghi.npz", frames)
    with open_camera("replay", file=str(tmp_path / "ghi.npz")) as cam:
        again = list(cam)
    assert len(again) == 3 and again[2].stamp == pytest.approx(frames[2].stamp)
    a, b = frames[0].cloud(), again[0].cloud()
    assert np.nanmax(np.abs(a - b)) < 0.001               # lưu theo mm
    assert (np.isnan(a) == np.isnan(b)).all()


def test_errors_tell_what_to_do(monkeypatch, tmp_path):
    with pytest.raises(CameraError, match="realsense"):
        open_camera("kinect9000")
    with pytest.raises(CameraError, match="khong_co.npz"):
        open_camera("replay", file=str(tmp_path / "khong_co.npz"))
    import importlib

    real = importlib.import_module

    def missing(name, *a):
        if name == "pyrealsense2":
            raise ImportError(name)
        return real(name, *a)

    monkeypatch.setattr(importlib, "import_module", missing)
    with pytest.raises(CameraError, match="pip install pyrealsense2"):
        open_camera("realsense")


# --------------------------------------------------------------------------- RealSense
def _record_realsense(rs, path, frames, cam: s.PinholeCamera, fps=30):
    """Ghi ảnh depth (mét) ra file bằng CHÍNH SDK Intel, giả một D435 z16."""
    dev = rs.software_device()
    dev.register_info(rs.camera_info.name, "D435 giả lập")
    dev.register_info(rs.camera_info.serial_number, "000000000001")
    sensor = dev.add_sensor("Stereo Module")
    K = rs.intrinsics()
    K.width, K.height, K.fx, K.fy, K.ppx, K.ppy = cam.width, cam.height, cam.fx, cam.fy, cam.cx, cam.cy
    K.model, K.coeffs = rs.distortion.brown_conrady, [0.0] * 5
    vs = rs.video_stream()
    vs.type, vs.index, vs.uid, vs.fmt, vs.bpp = rs.stream.depth, 0, 1, rs.format.z16, 2
    vs.width, vs.height, vs.fps, vs.intrinsics = cam.width, cam.height, fps, K
    profile = sensor.add_video_stream(vs)
    sensor.add_read_only_option(rs.option.depth_units, 0.001)
    rec = None
    for ext in (".db3", ".bag"):                 # SDK mới ghi .db3 (rosbag2), SDK cũ ghi .bag
        try:
            rec = rs.recorder(str(path) + ext, dev)
            break
        except RuntimeError:
            continue
    out = rec.query_sensors()[0]
    queue = rs.frame_queue(50)
    out.open(out.get_stream_profiles()[0])
    out.start(queue)
    for k, Z in enumerate(frames):
        f = rs.software_video_frame()
        f.pixels = np.ascontiguousarray((Z * 1000 + 0.5).astype(np.uint16))
        f.stride, f.bpp, f.frame_number = cam.width * 2, 2, k + 1
        f.timestamp, f.domain = 1000.0 * k / fps, rs.timestamp_domain.hardware_clock
        f.profile = profile.as_video_stream_profile()
        sensor.on_video_frame(f)
        time.sleep(0.005)
    time.sleep(0.2)
    out.stop()
    out.close()
    return str(path) + ext


def test_realsense_recording_to_pallet_pose(tmp_path):
    """File SDK Intel -> pipeline + bộ lọc của librealsense -> cloud -> pose đúng tới vài mm."""
    rs = pytest.importorskip("pyrealsense2")
    intr = s.PinholeCamera.from_hfov(848, 480, 87.0)
    x, y, yaw = 1.6, 0.10, 8.0
    with SyntheticCamera(x, y, yaw, scene="row_load", frames=3, camera=intr) as cam:
        T, truth = cam.T_base_optical, [f.depth for f in cam]
    file = _record_realsense(rs, tmp_path / "pallet", truth, intr)
    est = e.DockPoseEstimator(tp.template_from_boxes(s.euro_pallet_boxes(), "euro_pallet"))
    n = 0
    with open_camera("realsense", file=file) as cam:
        for frame in cam:
            n += 1
            assert frame.depth.shape == (240, 424)        # decimation 2
            C = frame.cloud().reshape(-1, 3)
            C = C[np.isfinite(C).all(axis=1)]
            det = est.process(g.transform_points(T, C), T[:3, 3])
            assert det.status == e.Status.OK, det.message
            ex, ey, eyaw = g.pose2d(det.T_base_obj)
            assert np.hypot(ex - x, ey - y) < 0.01 and abs(np.degrees(eyaw) - yaw) < 0.6
    assert n == 3


class FakeRealSense:
    """pyrealsense2 giả: máy chỉ chạy được một số chế độ (cổng USB 2, hoặc dòng máy khác)."""

    def __init__(self, modes):
        from types import SimpleNamespace as NS

        self.tried = tried = []
        info = NS(serial_number="serial", name="name")
        device = NS(get_info=lambda k: {"serial": "123", "name": "D435 USB2"}[k])

        class Config:
            enable_device = staticmethod(lambda serial: None)

            def enable_stream(self, stream, w, h, fmt, fps):
                self.mode = (w, h, fps)

        class Pipeline:
            def start(self, cfg):
                tried.append(cfg.mode)
                if cfg.mode not in modes:
                    raise RuntimeError("Couldn't resolve requests")
                return NS(get_device=lambda: device)

        def block(*a):
            return NS()

        self.api = NS(config=Config, pipeline=Pipeline, camera_info=info, stream=NS(depth="depth"), format=NS(z16="z16"),
                      context=lambda: NS(query_devices=lambda: [device]), decimation_filter=block,
                      disparity_transform=block, spatial_filter=block)


@pytest.mark.parametrize("modes, chosen", [([(848, 480, 30), (640, 480, 30)], (848, 480, 30)),
                                           ([(640, 480, 15), (480, 270, 15)], (640, 480, 15))])
def test_realsense_picks_a_mode_the_port_can_carry(monkeypatch, modes, chosen):
    """USB 2 không chạy nổi 848x480@30: tự lùi xuống chế độ chạy được thay vì báo lỗi."""
    from camera3d_docking.cameras import realsense

    fake = FakeRealSense(modes)
    monkeypatch.setattr(realsense, "import_sdk", lambda *a: fake.api)
    cam = realsense.RealSenseCamera()
    assert fake.tried[-1] == chosen and "D435 USB2" in cam.name
    with pytest.raises(CameraError, match="1280x720@30"):                 # nói rõ chế độ thì không tự đổi
        realsense.RealSenseCamera(width=1280, height=720)
    fake = FakeRealSense([])
    monkeypatch.setattr(realsense, "import_sdk", lambda *a: fake.api)
    with pytest.raises(CameraError, match="USB"):
        realsense.RealSenseCamera()


def test_only_cameras_whose_sdk_is_installed_are_tried(monkeypatch):
    """Dockerfile và start.ps1 ghi SDK đã cài vào biến CAMERAS; không có biến thì thử hết."""
    from camera3d_docking.cameras import LOCAL, local_cameras

    monkeypatch.delenv("CAMERAS", raising=False)
    assert local_cameras() == LOCAL
    monkeypatch.setenv("CAMERAS", "orbbec realsense")
    assert local_cameras() == ("orbbec", "realsense")
    monkeypatch.setenv("CAMERAS", "none")
    assert local_cameras() == ()
