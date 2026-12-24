"""Ảnh cho giao diện: tô màu ảnh độ sâu, vẽ đám mây lidar, nén PNG bằng thư viện chuẩn, chiếu nét vẽ 3D lên ảnh."""
from __future__ import annotations

import struct
import zlib

import numpy as np

from ..core.calibration import Mount
from ..core.geometry import inv_T, transform_points

NEAR, FAR = 0.3, 4.0                             # m; ngoài khoảng này màu không đổi nữa
VOID = (9, 20, 33)                               # chỗ camera không đo được
# Xanh mực vạch dấu: gần sáng, xa tối. Một màu duy nhất nên thấy ngay cái gì gần hơn.
RAMP = np.array([(236, 244, 250), (164, 200, 226), (92, 148, 190), (45, 98, 142), (24, 62, 98), (15, 40, 66)], float)


def png(rgb: np.ndarray) -> bytes:
    """(H, W, 3) uint8 -> PNG."""
    h, w = rgb.shape[:2]
    rows = np.zeros((h, 1 + 3 * w), np.uint8)    # byte đầu mỗi hàng 0: không lọc
    rows[:, 1:] = rgb.reshape(h, -1)

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows.tobytes(), 1)) + chunk(b"IEND", b""))


def _color(distance: np.ndarray) -> np.ndarray:
    t = np.sqrt(np.clip((distance - NEAR) / (FAR - NEAR), 0.0, 1.0)) * (len(RAMP) - 1)      # căn: ưu tiên vùng gần
    k = np.minimum(t.astype(int), len(RAMP) - 2)
    return RAMP[k] + (RAMP[k + 1] - RAMP[k]) * (t - k)[..., None]


def shade(depth: np.ndarray) -> np.ndarray:
    """Ảnh độ sâu (m) -> RGB: màu theo khoảng cách, sáng tối theo hướng bề mặt nên thấy được hình khối."""
    Z = np.nan_to_num(np.asarray(depth, dtype=np.float32))
    ok = Z > 0.05
    rgb = _color(Z)
    # Bề mặt đổi độ sâu nhanh (hông vật, mép) thì tối đi; so tương đối theo Z nên gần xa như nhau.
    dv, du = np.gradient(np.where(ok, Z, 0.0))
    slope = (np.abs(du) + 0.6 * np.abs(dv)) / np.maximum(Z, 0.1)
    rgb *= np.clip(1.08 - 9.0 * slope, 0.55, 1.08)[..., None]
    rgb[~ok] = VOID
    return np.clip(rgb, 0, 255).astype(np.uint8)


def project(frame, T_opt_obj: np.ndarray, segments: np.ndarray, near: float = 0.1) -> np.ndarray:
    """Các đoạn (K, 2, 3) trong frame vật -> (K', 2, 2) tọa độ ảnh trong [0, 1] (có thể tràn ra ngoài ảnh).

    Nội tham số suy từ chính bảng tia của khung hình nên đúng với mọi loại camera.
    """
    h, w = frame.depth.shape
    fx, cx = np.polyfit(frame.rays[h // 2, :, 0], np.arange(w), 1)
    fy, cy = np.polyfit(frame.rays[:, w // 2, 1], np.arange(h), 1)
    return _on_image(transform_points(T_opt_obj, np.asarray(segments, float).reshape(-1, 3)), (fx, fy, cx, cy), (w, h),
                     near)


def _on_image(points, lens, size, near: float = 0.1) -> np.ndarray:
    P, (fx, fy, cx, cy), (w, h) = points.reshape(-1, 2, 3), lens, size
    P = P[(P[..., 2] > near).any(axis=1)]
    for a, b in ((0, 1), (1, 0)):                # đầu nằm sau camera: cắt đoạn tại mặt phẳng z = near
        cut = P[:, a, 2] <= near
        s = (near - P[cut, a, 2]) / (P[cut, b, 2] - P[cut, a, 2])
        P[cut, a] += s[:, None] * (P[cut, b] - P[cut, a])
    return np.stack([(fx * P[..., 0] / P[..., 2] + cx + 0.5) / w, (fy * P[..., 1] / P[..., 2] + cy + 0.5) / h], -1)


class DepthPicture:
    """Hình của camera: ảnh độ sâu tô màu."""

    def __init__(self, frame):
        self.frame, self.stamp, self.size = frame, frame.stamp, frame.depth.shape[::-1]

    def rgb(self) -> np.ndarray:
        return shade(self.frame.depth)

    def lines(self, T_opt_obj, segments) -> np.ndarray:
        return project(self.frame, T_opt_obj, segments)


class CloudPicture:
    """Hình của lidar: đám mây điểm nhìn chếch từ trên cao phía sau xe, càng gần lidar càng sáng.

    Lidar không có ảnh; vẽ từ đúng chỗ đặt nó thì chỉ thấy mấy vạch ngang. ``height``: vật cao thì lùi ra xa hơn.
    """
    size, LENS = (640, 360), (560.0, 560.0, 319.5, 179.5)

    def __init__(self, frame, mount: Mount, height: float = 0.2):
        self.frame, self.stamp, self.T_base_lidar = frame, frame.stamp, mount.T_base_link()
        seat = Mount(mount.x - 0.9 - 0.8 * height, mount.y, 1.25 + 0.5 * height, 0.0, 28.0, 0.0)
        self.eye, self.T_view_base = np.array([seat.x, seat.y, seat.z]), inv_T(seat.T_base_optical())
        self.T_view_opt = self.T_view_base @ mount.T_base_optical()

    def rgb(self) -> np.ndarray:
        (w, h), (fx, fy, cx, cy) = self.size, self.LENS
        out, P = np.full((h, w, 3), VOID, np.uint8), np.asarray(self.frame.points, float)
        r = np.linalg.norm(P, axis=1)
        X, Y, Z = transform_points(self.T_view_base @ self.T_base_lidar, P).T
        far_first = np.argsort(-Z)
        k = far_first[((r > 1e-3) & (Z > 0.1))[far_first]]              # điểm gần vẽ sau nên che điểm xa
        u, v = np.floor(fx * X[k] / Z[k] + cx).astype(int), np.floor(fy * Y[k] / Z[k] + cy).astype(int)
        rgb, dot = _color(0.5 * r[k]), 3 if self.frame.planar else 2    # chấm thưa trên nền tối: tô sáng hơn ảnh đặc
        for du, dv in np.ndindex(dot, dot):
            i = (u + du >= 0) & (u + du < w) & (v + dv >= 0) & (v + dv < h)
            out[v[i] + dv, u[i] + du] = rgb[i]
        return out

    def lines(self, T_opt_obj, segments) -> np.ndarray:
        """``T_opt_obj``: vật trong trục quang học của lidar, như ``project``."""
        P = transform_points(self.T_view_opt @ T_opt_obj, np.asarray(segments, float).reshape(-1, 3))
        return _on_image(P, self.LENS, self.size)
