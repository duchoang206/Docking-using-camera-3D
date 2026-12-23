"""Intel RealSense D4xx qua pyrealsense2 (camera thật, hoặc file ghi .bag / .db3 của SDK).

Đọc depth ở 848x480 (độ phân giải gốc của D435/D455 — nhiễu thấp nhất) rồi decimation 2 thành
424x240: ít điểm hơn mà mỗi điểm chính xác hơn so với đọc thẳng 424x240. Mặc định TẮT:
- lọc thời gian: trộn khung cũ nên pose bị trễ khi robot đang chạy;
- lấp lỗ (hole filling): bịa điểm vào hốc càng, đúng chỗ thuật toán cần thấy là trống.
"""
from __future__ import annotations

import time

import numpy as np

from ..core.depth import DepthFrame, pixel_rays
from .base import CameraError, DepthCamera, capture_time, import_sdk


# Thử lần lượt: cổng hoặc cáp USB 2 không chở nổi 848x480@30, vài dòng máy không có 848x480.
MODES = ((848, 480, 30), (640, 480, 30), (640, 480, 15), (480, 270, 15))


class RealSenseCamera(DepthCamera):
    def __init__(self, serial: str = "", file: str = "", width: int = 0, height: int = 0,
                 fps: int = 0, decimation: int = 2, spatial: bool = True, temporal: bool = False):
        """width/height/fps = 0: lấy chế độ tốt nhất trong ``MODES`` mà máy và cổng USB chạy được."""
        self.rs = rs = import_sdk("pyrealsense2", "pyrealsense2")
        self.playback = bool(file)
        if file:
            cfg = rs.config()
            cfg.enable_device_from_file(str(file), repeat_playback=False)
            cfg.enable_stream(rs.stream.depth)
            self.pipe = rs.pipeline()
            try:
                device = self.pipe.start(cfg).get_device()
            except RuntimeError as ex:
                raise CameraError(f"Không mở được file ghi {file!r}: {ex}") from ex
            device.as_playback().set_real_time(False)      # xử lý đủ mọi khung, không bỏ
        else:
            found = [d.get_info(rs.camera_info.serial_number) for d in rs.context().query_devices()]
            if not found or (serial and serial not in found):
                raise CameraError(f"Không thấy camera RealSense{serial and f' #{serial}'} (đang cắm: "
                                  f"{', '.join(found) or 'không có'}). Kiểm tra cáp USB 3, và thử "
                                  "mở camera bằng realsense-viewer")
            modes = [(width or 848, height or 480, fps or 30)] if width or height or fps else MODES
            device = self._start(serial or found[0], modes)
        info = rs.camera_info
        self.name = f"{device.get_info(info.name)} #{device.get_info(info.serial_number)}"
        self.filters = self._make_filters(decimation, spatial, temporal)
        self._rays = {}

    def _start(self, serial: str, modes):
        rs, reason = self.rs, None
        for w, h, fps in modes:
            cfg = rs.config()
            cfg.enable_device(serial)
            cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
            self.pipe = rs.pipeline()
            try:
                return self.pipe.start(cfg).get_device()
            except RuntimeError as ex:
                reason = ex
        tried = ", ".join(f"{w}x{h}@{fps}" for w, h, fps in modes)
        raise CameraError(f"Không bật được depth ({tried}): {reason}. Thử cổng USB 3 và cáp khác, và đóng "
                          "chương trình khác đang dùng camera") from reason

    def _make_filters(self, decimation, spatial, temporal) -> list:
        rs, out = self.rs, []
        if decimation > 1:
            out.append(rs.decimation_filter(float(decimation)))
        if spatial or temporal:         # lọc trên disparity: nhiễu ở đó đều theo khoảng cách
            out.append(rs.disparity_transform(True))
            if spatial:
                out.append(rs.spatial_filter())
            if temporal:
                out.append(rs.temporal_filter())
            out.append(rs.disparity_transform(False))
        return out

    def _rays_of(self, frame) -> np.ndarray:
        """Bảng tia theo nội tham số của CHÍNH khung đã lọc (decimation làm đổi nội tham số)."""
        k = frame.profile.as_video_stream_profile().intrinsics
        key = (k.width, k.height, k.fx, k.fy, k.ppx, k.ppy)
        if key not in self._rays:
            if any(k.coeffs):           # có méo: để SDK tự khử theo đúng mô hình của máy
                deproject = self.rs.rs2_deproject_pixel_to_point
                table = [[deproject(k, [u, v], 1.0)[:2] for u in range(k.width)]
                         for v in range(k.height)]
                self._rays[key] = np.asarray(table, dtype=np.float32)
            else:
                self._rays[key] = pixel_rays(k.width, k.height, k.fx, k.fy, k.ppx, k.ppy)
        return self._rays[key]

    def read(self, timeout: float = 2.0) -> DepthFrame | None:
        rs = self.rs
        try:
            frames = self.pipe.wait_for_frames(int(1000 * timeout))
        except RuntimeError as ex:
            if self.playback:
                return None
            raise CameraError(f"Mất khung hình RealSense: {ex}") from ex
        if not self.playback:           # xử lý chậm hơn camera: bỏ khung cũ, lấy khung mới nhất
            while (newer := self.pipe.poll_for_frames()).size() > 0:
                frames = newer
        depth = frames.get_depth_frame()
        ms, domain = depth.get_timestamp(), depth.get_frame_timestamp_domain()
        seq = depth.get_frame_number()
        for f in self.filters:
            depth = f.process(depth)
        depth = depth.as_depth_frame()
        if self.playback:
            stamp = 0.001 * ms
        elif domain == rs.timestamp_domain.hardware_clock:   # đồng hồ camera, không so được với máy
            stamp = time.monotonic()
        else:
            stamp = capture_time(time.time() - 0.001 * ms)
        Z = np.asanyarray(depth.get_data()).astype(np.float32) * np.float32(depth.get_units())
        return DepthFrame(Z, self._rays_of(depth), stamp, seq)

    def close(self) -> None:
        self.pipe.stop()
