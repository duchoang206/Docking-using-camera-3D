"""Camera hoặc lidar nằm ở chương trình khác, dữ liệu gửi tới qua mạng (tools/camera_bridge.py, lidar_bridge.py).

Cần khi phần xử lý chạy trong Docker trên Windows hoặc macOS: container ở đó không đọc được cổng USB. Lidar thì mỗi
hãng một kiểu đọc nên luôn đi đường này.
"""
from __future__ import annotations

import threading
import time

import numpy as np

from ..core.depth import DepthFrame
from ..core.lidar import MODELS, LidarFrame
from .base import CameraError, DepthCamera, capture_time


class RemoteCamera(DepthCamera):
    def __init__(self):
        self.name = "camera qua mạng"
        self._new = threading.Condition()
        self._rays, self._key, self._camera = None, "", self.name
        self._latest, self._seq, self._at = None, 0, -1e9          # (khung, loại lidar hoặc None, tên)
        self._read = 0

    def describe(self, key: str, rays: np.ndarray, name: str) -> None:
        """Bên gửi giới thiệu camera; ``key`` đổi mỗi khi nội tham số đổi."""
        with self._new:
            self._key, self._rays, self._camera = key, np.asarray(rays, dtype=np.float32), name

    def push(self, key: str, depth: np.ndarray, age: float) -> bool:
        """Nhận một khung (mét), chụp cách đây ``age`` giây. False: chưa biết camera này, cần gửi lại
        ``describe`` (máy đo vừa khởi động lại)."""
        with self._new:
            if self._rays is None or key != self._key or depth.shape != self._rays.shape[:2]:
                return False
            self._put(DepthFrame(depth, self._rays, capture_time(age), self._seq + 1), None, self._camera)
            return True

    def push_sweep(self, kind: str, points, times, age: float, name: str) -> None:
        """Nhận một vòng quét của lidar loại ``kind``: điểm (N, 3) m trong trục lidar (x tới trước, y trái, z lên), và
        nếu biết thì giờ đo từng điểm (N,), giây so với lúc ``age`` giây trước."""
        if kind not in MODELS:
            raise ValueError(f"Không có loại lidar {kind!r}, chỉ nhận {', '.join(MODELS)}")
        P = np.asarray(points, dtype=np.float32)
        ok = np.isfinite(P).all(axis=1)
        t = None if times is None else np.nan_to_num(np.asarray(times, dtype=float))[ok]
        with self._new:
            self._put(LidarFrame(P[ok], capture_time(age), t, MODELS[kind].planar, self._seq + 1), MODELS[kind], name)

    def _put(self, *latest) -> None:
        self._latest, self._seq, self._at = latest, self._seq + 1, time.monotonic()
        self._new.notify_all()

    @property
    def alive(self) -> bool:
        return time.monotonic() - self._at < 2.0

    def read(self, timeout: float = 2.0):
        with self._new:
            if not self._new.wait_for(lambda: self._seq != self._read, timeout):
                raise CameraError("Không còn nhận được vòng quét nào từ chương trình đọc lidar (lidar_bridge)" if self.model
                                  else "Chưa nhận được hình từ chương trình đọc camera (camera_bridge)")
            self._read = self._seq
            frame, self.model, self.name = self._latest
            return frame
