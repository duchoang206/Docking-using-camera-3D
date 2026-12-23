"""Lấy depth trực tiếp từ SDK camera, không cần ROS. Mọi camera cho ra cùng một ``DepthFrame``.

    with open_camera("realsense") as cam:
        for frame in cam:
            points = frame.cloud()        # (H, W, 3) mét, frame quang học

SDK chỉ được import khi mở đúng loại camera đó. Đã có ROS 2 thì không cần gói này: chạy driver của
hãng rồi trỏ ``points_topic`` vào topic PointCloud2.
"""
from __future__ import annotations

import os
from importlib import import_module

from .base import CameraError, DepthCamera

CAMERAS = {
    "realsense": ("realsense", "RealSenseCamera"),   # Intel RealSense D4xx (pyrealsense2)
    "orbbec": ("orbbec", "OrbbecCamera"),            # Orbbec Gemini / Femto / Astra (pyorbbecsdk2)
    "oakd": ("oakd", "OakDCamera"),                  # Luxonis OAK-D (depthai v3)
    "replay": ("virtual", "ReplayCamera"),           # phát lại file .npz đã ghi từ camera bất kỳ
    "synthetic": ("virtual", "SyntheticCamera"),     # cảnh dựng sẵn, chạy thử khi chưa có camera
}
LOCAL = ("realsense", "orbbec", "oakd")              # camera thật cắm vào máy, theo thứ tự tìm


def open_camera(kind: str, **options) -> DepthCamera:
    """Mở camera theo tên; ``options`` là tham số khởi tạo của lớp tương ứng."""
    if kind not in CAMERAS:
        raise CameraError(f"Không biết loại camera {kind!r}. Các loại: {', '.join(CAMERAS)}")
    module, cls = CAMERAS[kind]
    return getattr(import_module(f".{module}", __name__), cls)(**options)


def local_cameras() -> tuple:
    """Những camera máy này đọc được: biến CAMERAS kể tên các SDK đã cài (Dockerfile, start.ps1), "none" là không có."""
    return tuple(k for k in os.environ.get("CAMERAS", " ".join(LOCAL)).split() if k in LOCAL)


def open_first(kinds=LOCAL, opener=open_camera, **options) -> DepthCamera:
    """Mở camera đầu tiên tìm thấy; không thấy máy nào thì báo lý do của từng loại."""
    reasons = []
    for kind in kinds:
        try:
            return opener(kind, **options)
        except CameraError as ex:
            reasons.append(f"{kind}: {ex}")
    raise CameraError("; ".join(reasons))


__all__ = ["CAMERAS", "LOCAL", "CameraError", "DepthCamera", "local_cameras", "open_camera", "open_first"]
