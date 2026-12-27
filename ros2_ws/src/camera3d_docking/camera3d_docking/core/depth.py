"""Ảnh độ sâu (depth) -> đám mây điểm, dùng chung cho MỌI camera (thuần numpy, không ROS/SDK).

Pixel (u, v) có độ sâu Z (đo dọc trục z quang học, KHÔNG phải độ dài tia) là điểm
    X = Z·(u − cx)/fx ,  Y = Z·(v − cy)/fy , Z        (x phải, y xuống, z tới trước)
Tỷ số (X/Z, Y/Z) của mỗi pixel không đổi giữa các khung nên tính sẵn một lần (``pixel_rays``), mỗi
khung chỉ còn một phép nhân. Camera có méo ống kính (đa số loại ToF) chỉ khác ở bảng này.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def pixel_rays(width: int, height: int, fx: float, fy: float, cx: float, cy: float,
               dist=()) -> np.ndarray:
    """Bảng (H, W, 2) float32 chứa (X/Z, Y/Z) của từng pixel.

    ``dist``: hệ số méo theo thứ tự OpenCV (k1, k2, p1, p2, k3, k4, k5, k6); thiếu coi như 0.
    """
    xd, yd = np.meshgrid((np.arange(width) - cx) / fx, (np.arange(height) - cy) / fy)
    k1, k2, p1, p2, k3, k4, k5, k6 = (tuple(float(c) for c in dist) + (0.0,) * 8)[:8]
    x, y = xd, yd
    if any((k1, k2, p1, p2, k3, k4, k5, k6)):
        for _ in range(30):                       # đảo mô hình méo bằng lặp điểm bất động
            r2 = x * x + y * y
            radial = (1 + ((k3 * r2 + k2) * r2 + k1) * r2) / (1 + ((k6 * r2 + k5) * r2 + k4) * r2)
            dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
            dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
            x, y = (xd - dx) / radial, (yd - dy) / radial
    return np.stack([x, y], axis=-1).astype(np.float32)


@dataclass
class DepthFrame:
    """Một khung depth từ camera bất kỳ — đầu ra chung của gói ``cameras``."""
    depth: np.ndarray             # (H, W) float32, mét; 0 hoặc NaN = không đo được
    rays: np.ndarray              # (H, W, 2) từ pixel_rays()
    stamp: float                  # thời điểm CHỤP, theo time.monotonic() (giây)
    seq: int = 0

    def view(self, T_base_optical) -> "View":
        """Khung hình này nhìn được từ đâu tới đâu, khi camera gắn ở ``T_base_optical``."""
        r = self.rays
        rim = np.concatenate([r[0], r[-1], r[:, 0], r[:, -1]])      # tia xa nhất luôn nằm ở viền ảnh, dù ống kính méo
        return View(np.asarray(T_base_optical, dtype=float), rim.min(axis=0), rim.max(axis=0))

    def cloud(self, stride: int = 1, min_range: float = 0.15, max_range: float = 6.0) -> np.ndarray:
        """Đám mây organized (H', W', 3) float32 trong frame quang học; NaN = không đo được."""
        Z = np.asarray(self.depth[::stride, ::stride], dtype=np.float32)
        with np.errstate(invalid="ignore"):
            Z = np.where((Z >= min_range) & (Z <= max_range), Z, np.float32(np.nan))
        return np.concatenate([self.rays[::stride, ::stride] * Z[..., None], Z[..., None]], axis=-1)


@dataclass(frozen=True)
class View:
    """Giới hạn khung hình của một camera đã gắn trên robot."""
    T_base_optical: np.ndarray
    lo: np.ndarray                # (X/Z, Y/Z) ở góc trái trên của ảnh
    hi: np.ndarray                # ... ở góc phải dưới

    def misses(self, points_base) -> np.ndarray:
        """(N,) bool: điểm nằm CAO hơn hoặc THẤP hơn khung hình, nên có vật ở đó camera cũng không thấy.

        Không tính phía trái, phải: vật bị ảnh cắt ngang thì không biết nó rộng bao nhiêu, phải coi là thiếu.
        """
        R, t = self.T_base_optical[:3, :3], self.T_base_optical[:3, 3]
        P = (np.asarray(points_base, dtype=float) - t) @ R
        k = 1 if abs(R[2, 1]) >= abs(R[2, 0]) else 0           # trục ảnh gần phương thẳng đứng nhất
        Z = np.maximum(P[:, 2], 1e-6)
        return (P[:, 2] <= 0.0) | (P[:, k] < self.lo[k] * Z) | (P[:, k] > self.hi[k] * Z)
