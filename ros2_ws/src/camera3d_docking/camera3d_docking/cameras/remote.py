"""Camera nằm ở chương trình khác: khung depth được gửi tới qua mạng (xem tools/camera_bridge.py).

Cần khi phần xử lý chạy trong Docker trên Windows hoặc macOS: container ở đó không đọc được cổng USB.
"""
from __future__ import annotations

import threading
import time

import numpy as np

from ..core.depth import DepthFrame
from .base import CameraError, DepthCamera, capture_time


class RemoteCamera(DepthCamera):
    def __init__(self):
        self.name = "camera qua mạng"
        self._new = threading.Condition()
        self._rays, self._key = None, ""
        self._frame, self._seq, self._at = None, 0, -1e9
        self._read = 0

    def describe(self, key: str, rays: np.ndarray, name: str) -> None:
        """Bên gửi giới thiệu camera; ``key`` đổi mỗi khi nội tham số đổi."""
        with self._new:
            self._key, self._rays, self.name = key, np.asarray(rays, dtype=np.float32), name

    def push(self, key: str, depth: np.ndarray, age: float) -> bool:
        """Nhận một khung (mét), chụp cách đây ``age`` giây. False: chưa biết camera này, cần gửi lại
        ``describe`` (máy đo vừa khởi động lại)."""
        with self._new:
            if self._rays is None or key != self._key or depth.shape != self._rays.shape[:2]:
                return False
            self._seq += 1
            self._at = time.monotonic()
            self._frame = DepthFrame(depth, self._rays, capture_time(age), self._seq)
            self._new.notify_all()
            return True

    @property
    def alive(self) -> bool:
        return time.monotonic() - self._at < 2.0

    def read(self, timeout: float = 2.0) -> DepthFrame | None:
        with self._new:
            if not self._new.wait_for(lambda: self._seq != self._read, timeout):
                raise CameraError("Chưa nhận được hình từ chương trình đọc camera (camera_bridge)")
            self._read = self._seq
            return self._frame
