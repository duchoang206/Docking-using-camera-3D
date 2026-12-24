"""Giao diện chung của mọi camera depth.

Thêm một hãng mới: kế thừa ``DepthCamera``, viết ``read()`` trả ``DepthFrame`` (depth đổi ra MÉT,
``rays`` từ nội tham số của đúng ảnh depth đó) và ``close()``, rồi thêm một dòng vào ``CAMERAS``.
"""
from __future__ import annotations

import time

from ..core.depth import DepthFrame


class CameraError(RuntimeError):
    """Không mở được camera / mất kết nối. Thông báo nói rõ cách xử lý."""


def import_sdk(module: str, package: str):
    """Import SDK của hãng, báo rõ lệnh cài nếu thiếu."""
    from importlib import import_module

    try:
        return import_module(module)
    except ImportError as ex:
        raise CameraError(f"Chưa cài SDK {module!r} ({ex}). Cài bằng: pip install {package}") from ex


def capture_time(age: float) -> float:
    """time.monotonic() lúc CHỤP, từ tuổi khung (giây) do SDK báo. Tuổi vô lý -> lấy lúc nhận."""
    now = time.monotonic()
    return now - age if 0.0 <= age < 1.0 else now


class DepthCamera:
    name = "camera"                  # để in ra màn hình; lớp con nên gán tên máy và số serial
    model = None                     # lidar: ``LidarModel`` của nó, và ``read()`` trả ``LidarFrame``

    def read(self, timeout: float = 2.0) -> DepthFrame | None:
        """Khung MỚI NHẤT; None khi hết dữ liệu (phát lại file). Mất kết nối -> CameraError."""
        raise NotImplementedError

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __iter__(self):
        while (frame := self.read()) is not None:
            yield frame
