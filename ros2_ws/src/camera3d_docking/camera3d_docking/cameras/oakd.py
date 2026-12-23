"""Luxonis OAK-D (Lite / Pro / S2...) qua depthai v3. Depth stereo tính ngay trên camera."""
from __future__ import annotations

from datetime import timedelta

import numpy as np

from ..core.depth import DepthFrame, pixel_rays
from .base import CameraError, DepthCamera, capture_time, import_sdk


class OakDCamera(DepthCamera):
    def __init__(self, serial: str = "", width: int = 640, height: int = 400, fps: int = 15):
        self.dai = dai = import_sdk("depthai", "depthai")
        if not hasattr(dai, "ImgTransformation"):
            raise CameraError("Cần depthai v3 trở lên: pip install -U depthai")
        try:
            device = dai.Device(dai.DeviceInfo(serial)) if serial else dai.Device()
        except RuntimeError as ex:
            raise CameraError(f"Không thấy camera OAK-D{serial and f' #{serial}'}: {ex}. "
                              "Kiểm tra cáp USB 3") from ex
        self.name = f"OAK-D #{device.getDeviceId()}"
        self.pipeline = dai.Pipeline(device)
        self.queue = self._build(dai, self.pipeline, width, height, fps)
        self.pipeline.start()
        self._rays = {}

    @staticmethod
    def _build(dai, pipeline, width: int, height: int, fps: int):
        eyes = [pipeline.create(dai.node.Camera).build(socket).requestOutput((width, height), fps=fps)
                for socket in (dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C)]
        stereo = pipeline.create(dai.node.StereoDepth).build(*eyes)
        stereo.setLeftRightCheck(True)       # bỏ điểm chỉ một mắt thấy (viền vật)
        stereo.setExtendedDisparity(True)    # thấy gần hơn một nửa: cần cho đoạn cuối docking
        stereo.setSubpixel(True)             # depth mịn hơn ở xa
        return stereo.depth.createOutputQueue(maxSize=1, blocking=False)

    def _convert(self, img, now: timedelta) -> DepthFrame:
        t = img.getTransformation()
        K, dist = t.getIntrinsicMatrix(), t.getDistortionCoefficients()
        key = (img.getWidth(), img.getHeight(), K[0][0], K[1][1], K[0][2], K[1][2], tuple(dist)[:8])
        if key not in self._rays:
            self._rays[key] = pixel_rays(*key)
        stamp = capture_time((now - img.getTimestamp()).total_seconds())
        return DepthFrame(img.getFrame().astype(np.float32) * 0.001, self._rays[key], stamp,
                          img.getSequenceNum())

    def read(self, timeout: float = 2.0) -> DepthFrame | None:
        img = self.queue.get(timedelta(seconds=timeout))
        if img is None:
            raise CameraError("Mất khung hình OAK-D (quá thời gian chờ)")
        return self._convert(img, self.dai.Clock.now())

    def close(self) -> None:
        self.pipeline.stop()
