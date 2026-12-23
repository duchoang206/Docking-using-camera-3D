"""Orbbec (Gemini, Femto, Astra...) qua pyorbbecsdk v2."""
from __future__ import annotations

import time

import numpy as np

from ..core.depth import DepthFrame, pixel_rays
from .base import CameraError, DepthCamera, capture_time, import_sdk


class OrbbecCamera(DepthCamera):
    def __init__(self, serial: str = "", width: int = 0, height: int = 0, fps: int = 0):
        """width/height/fps = 0: để camera tự chọn chế độ depth mặc định của nó."""
        ob = import_sdk("pyorbbecsdk", "pyorbbecsdk2")
        ob.Context.set_logger_to_file(ob.OBLogLevel.NONE, "")   # SDK mặc định rải thư mục Log/ ra cwd
        self.context = ob.Context()
        devices = self.context.query_devices()
        found = [devices.get_device_serial_number_by_index(i) for i in range(devices.get_count())]
        # Phải kiểm tra trước: Pipeline() lúc không có máy làm SDK dừng luôn cả tiến trình Python.
        if not found or (serial and serial not in found):
            raise CameraError(f"Không thấy camera Orbbec{serial and f' #{serial}'} (đang cắm: "
                              f"{', '.join(found) or 'không có'}). Kiểm tra cáp USB 3 / nguồn")
        self.name = f"Orbbec #{serial or found[0]}"
        try:
            self.pipe = ob.Pipeline(devices.get_device_by_serial_number(serial or found[0]))
            profiles = self.pipe.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR)
            profile = (profiles.get_video_stream_profile(width, height, ob.OBFormat.Y16, fps) if width
                       else profiles.get_default_video_stream_profile())
            config = ob.Config()
            config.enable_stream(profile)
            self.pipe.start(config)
        except ob.OBError as ex:
            raise CameraError(f"Không bật được depth Orbbec {width}x{height}@{fps}: {ex}") from ex
        self.rays = self._make_rays(profile.get_intrinsic(), profile.get_distortion())
        self.seq = 0

    @staticmethod
    def _make_rays(k, d) -> np.ndarray:
        dist = (d.k1, d.k2, d.p1, d.p2, d.k3, d.k4, d.k5, d.k6)
        if any(dist) and d.model.name not in ("BROWN_CONRADY", "BROWN_CONRADY_K6"):
            raise CameraError(f"Chưa hỗ trợ mô hình méo {d.model.name} của camera này")
        return pixel_rays(k.width, k.height, k.fx, k.fy, k.cx, k.cy, dist)

    @staticmethod
    def _to_meters(depth) -> np.ndarray:
        raw = np.frombuffer(depth.get_data(), dtype=np.uint16)
        raw = raw.reshape(depth.get_height(), depth.get_width())
        return raw.astype(np.float32) * np.float32(0.001 * depth.get_depth_scale())   # scale: mm/đơn vị

    def read(self, timeout: float = 2.0) -> DepthFrame | None:
        frames = self.pipe.wait_for_frames(int(1000 * timeout))
        depth = frames.get_depth_frame() if frames is not None else None
        if depth is None:
            raise CameraError("Mất khung hình Orbbec (quá thời gian chờ)")
        self.seq += 1
        stamp = capture_time(time.time() - 1e-6 * depth.get_system_timestamp_us())
        return DepthFrame(self._to_meters(depth), self.rays, stamp, self.seq)

    def close(self) -> None:
        self.pipe.stop()
