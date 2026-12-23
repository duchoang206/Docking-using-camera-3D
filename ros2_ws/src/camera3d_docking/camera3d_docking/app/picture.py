"""Ảnh cho giao diện: tô màu ảnh độ sâu, nén PNG bằng thư viện chuẩn, chiếu nét vẽ 3D lên ảnh."""
from __future__ import annotations

import struct
import zlib

import numpy as np

from ..core.geometry import transform_points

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


def shade(depth: np.ndarray) -> np.ndarray:
    """Ảnh độ sâu (m) -> RGB: màu theo khoảng cách, sáng tối theo hướng bề mặt nên thấy được hình khối."""
    Z = np.nan_to_num(np.asarray(depth, dtype=np.float32))
    ok = Z > 0.05
    t = np.sqrt(np.clip((Z - NEAR) / (FAR - NEAR), 0.0, 1.0)) * (len(RAMP) - 1)      # căn: ưu tiên vùng gần
    k = np.minimum(t.astype(int), len(RAMP) - 2)
    rgb = RAMP[k] + (RAMP[k + 1] - RAMP[k]) * (t - k)[..., None]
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
    P = transform_points(T_opt_obj, np.asarray(segments, float).reshape(-1, 3)).reshape(-1, 2, 3)
    P = P[(P[..., 2] > near).any(axis=1)]
    for a, b in ((0, 1), (1, 0)):                # đầu nằm sau camera: cắt đoạn tại mặt phẳng z = near
        cut = P[:, a, 2] <= near
        s = (near - P[cut, a, 2]) / (P[cut, b, 2] - P[cut, a, 2])
        P[cut, a] += s[:, None] * (P[cut, b] - P[cut, a])
    fx, cx = np.polyfit(frame.rays[h // 2, :, 0], np.arange(w), 1)
    fy, cy = np.polyfit(frame.rays[:, w // 2, 1], np.arange(h), 1)
    return np.stack([(fx * P[..., 0] / P[..., 2] + cx + 0.5) / w, (fy * P[..., 1] / P[..., 2] + cy + 0.5) / h], -1)
