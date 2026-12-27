"""Camera không cần phần cứng: phát lại dữ liệu đã ghi, và cảnh dựng bằng ray-cast."""
from __future__ import annotations

import numpy as np

from ..core.depth import DepthFrame, pixel_rays
from ..core.shapes import DepthNoise, PinholeCamera, camera_mount, euro_pallet_boxes
from ..core.stereo import StereoNoise, realsense_filters
from ..core.synthetic import render_scene, warehouse_clutter
from .base import CameraError, DepthCamera


def save_recording(path, frames) -> None:
    """Ghi các ``DepthFrame`` (cùng kích thước) ra .npz để phân tích lại hoặc gửi cho người khác."""
    frames = list(frames)
    mm = np.stack([np.nan_to_num(f.depth) for f in frames]) * 1000.0
    np.savez_compressed(path, depth_mm=np.clip(mm + 0.5, 0, 65535).astype(np.uint16),
                        rays=frames[0].rays, stamps=np.array([f.stamp for f in frames]))


class ReplayCamera(DepthCamera):
    """Phát lại file của ``save_recording``."""

    def __init__(self, file: str):
        try:
            with np.load(file, allow_pickle=False) as d:
                self.depth, self.rays, self.stamps = d["depth_mm"], d["rays"], d["stamps"]
        except (OSError, KeyError, ValueError) as ex:
            raise CameraError(f"Không đọc được file ghi {file!r}: {ex}") from ex
        self.name = f"phát lại {file} ({len(self.depth)} khung)"
        self.k = 0

    def read(self, timeout: float = 2.0) -> DepthFrame | None:
        if self.k >= len(self.depth):
            return None
        k, self.k = self.k, self.k + 1
        return DepthFrame(self.depth[k].astype(np.float32) * 0.001, self.rays, float(self.stamps[k]), k)


class SyntheticCamera(DepthCamera):
    """Camera ảo giống D435 (424x240) gắn trên robot, nhìn một vật đứng yên trong kho.

    ``robot_pose`` (x, y, yaw) đổi được giữa các lần đọc -> dùng làm mô phỏng vòng kín.
    ``noise=StereoNoise()``: nhiễu sát máy thật hơn, chậm hơn nhiều (0,2-0,3 s mỗi khung).
    """

    def __init__(self, distance: float = 1.8, lateral: float = 0.10, yaw_deg: float = 8.0,
                 scene: str = "clean", frames: int = 0, fps: float = 10.0, boxes=None,
                 mount=(0.25, 0.30, 10.0), camera: PinholeCamera | None = None,
                 noise: DepthNoise | StereoNoise | None = DepthNoise(), seed: int = 0):
        self.stereo = isinstance(noise, StereoNoise)
        self.camera = camera or PinholeCamera.from_hfov(*((848, 480) if self.stereo else (424, 240)), 87.0)
        c, k = self.camera, 2 if self.stereo else 1                 # bộ lọc của RealSense thu nhỏ ảnh 2 lần
        self.rays = pixel_rays(c.width // k, c.height // k, c.fx / k, c.fy / k, c.cx / k, c.cy / k)
        self._still = None                                          # (chỗ đứng, độ sâu đúng, phần nhiễu đứng yên)
        self.cam_x, self.cam_h, self.cam_pitch = mount[0], mount[1], np.radians(mount[2])
        self.T_base_optical = camera_mount(self.cam_x, self.cam_h, self.cam_pitch)
        self.object_pose = (distance, lateral, float(np.radians(yaw_deg)))
        self.boxes = euro_pallet_boxes() if boxes is None else boxes
        self.extra = warehouse_clutter(scene, *self.object_pose)
        self.robot_pose = (0.0, 0.0, 0.0)
        self.frames, self.fps, self.noise, self.k = frames, fps, noise, 0
        self.rng = np.random.default_rng(seed)
        self.name = f"camera ảo, cảnh {scene!r}, vật thật tại x={distance} y={lateral} yaw={yaw_deg}°"

    def read(self, timeout: float = 2.0) -> DepthFrame | None:
        if self.frames and self.k >= self.frames:
            return None
        if self._still is None or self._still[0] != self.robot_pose:           # đứng yên thì khỏi dựng lại cảnh
            sc = render_scene([(self.boxes, *self.object_pose)], robot_pose=self.robot_pose,
                              cam_x=self.cam_x, cam_height=self.cam_h, cam_pitch=self.cam_pitch, camera=self.camera,
                              noise=None if self.stereo else self.noise, rng=self.rng, extra_boxes=self.extra)
            Z = np.nan_to_num(sc["organized_optical"][..., 2])
            if self.stereo:
                self._still = (self.robot_pose, Z, self.noise.pattern(Z.shape, self.rng))
        if self.stereo:
            Z = realsense_filters(self.noise.apply(self._still[1], self.camera.fx, self.rng, self._still[2]),
                                  self.camera.fx)
        k, self.k = self.k, self.k + 1
        return DepthFrame(Z, self.rays, k / self.fps, k)
