"""Nhiễu của camera độ sâu stereo (kiểu RealSense D435) và bộ lọc của Intel, thuần numpy + scipy.

Nhiễu trắng từng điểm ảnh (``shapes.DepthNoise``) hiền hơn máy thật nhiều: ảnh stereo nhiễu thành MẢNG, mép vật béo
ra, bên trái vật gần có dải mù, và một phần nhiễu đứng yên theo thời gian (do vân bề mặt) nên lấy trung bình nhiều
khung cũng không hết. Dùng để thử nhận dạng khi chưa có camera; số liệu thật vẫn phải đo trên máy thật.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter, maximum_filter, minimum_filter


@dataclass(frozen=True)
class StereoNoise:
    """Độ lớn các loại nhiễu, tính bằng điểm ảnh của ảnh gốc (848x480)."""
    subpixel: float = 0.10       # độ lệch chuẩn của disparity. Intel công bố dưới 0.08-0.1 trên mặt có vân
    blob: float = 2.5            # cỡ mảng nhiễu
    fatten: int = 3              # vật gần béo ra tối đa
    holes: float = 0.03          # tỷ lệ lỗ trên mặt phẳng
    still: float = 0.5           # phần phương sai đứng yên theo thời gian (giả định, chưa đo trên máy thật)
    baseline: float = 0.050      # khoảng cách hai ống kính (m)

    def pattern(self, shape, rng) -> tuple:
        """Phần nhiễu đứng yên, dùng chung cho mọi khung chụp từ một chỗ."""
        return tuple(_blobs(shape, rng, k * self.blob) for k in (1, 3))

    def apply(self, Z, fx: float, rng, pattern=None) -> np.ndarray:
        """``Z``: độ sâu đúng (H, W) mét, 0 là không có gì. Trả độ sâu camera đo được, 0 là lỗ."""
        width, fb = Z.shape[1], fx * self.baseline
        disp = np.where(Z > 0, fb / np.maximum(Z, 1e-6), 0.0).astype(np.float32)
        if self.fatten:                                                  # mép béo ra không đều
            wide, slim = maximum_filter(disp, 2 * self.fatten + 1), maximum_filter(disp, 3)
            pick = _blobs(Z.shape, rng, 4.0)
            disp = np.where(pick > 0.6, wide, np.where(pick > -0.6, slim, disp))
        edge = maximum_filter(disp, 5) - minimum_filter(disp, 5) > 1.0
        good = disp > 0
        for k, (size, weight) in enumerate(((1, 0.8), (3, 0.6))):
            n = _blobs(Z.shape, rng, size * self.blob)
            if pattern is not None:
                n = np.sqrt(self.still) * pattern[k] + np.sqrt(1.0 - self.still) * n
            disp = disp + self.subpixel * weight * n
        right = np.arange(width, dtype=np.float32) - disp                # cột của cùng điểm đó trong ảnh phải
        nearest = np.minimum.accumulate(right[:, ::-1], axis=1)[:, ::-1]
        good &= (right < np.c_[nearest[:, 1:], np.full(len(Z), np.inf)] + 1.0) & (right >= 0)     # không bị che
        spots = _blobs(Z.shape, rng, 3.0)
        good &= spots <= np.where(edge & (self.holes > 0), 0.3, np.quantile(spots, 1.0 - self.holes))
        disp = np.round(disp * 32) / 32                                  # máy chỉ xuất tới 1/32 điểm ảnh
        return np.where(good & (disp > 0.5), fb / np.maximum(disp, 0.5), 0.0).astype(np.float32)


LEVELS = {"good": StereoNoise(subpixel=0.05, fatten=2, holes=0.01),       # đủ sáng, bề mặt có vân
          "typical": StereoNoise(),
          "poor": StereoNoise(subpixel=0.20, fatten=4, holes=0.10)}       # thiếu sáng, bề mặt trơn hoặc bóng


def _blobs(shape, rng, size: float) -> np.ndarray:
    n = gaussian_filter(rng.normal(size=shape).astype(np.float32), size, mode="wrap")
    return n / n.std()


def realsense_filters(Z, fx: float, baseline: float = 0.050, alpha: float = 0.5, delta: float = 0.625,
                      rounds: int = 2) -> np.ndarray:
    """Các bộ lọc ``cameras/realsense.py`` đang bật: thu nhỏ 2 lần (trung vị) rồi làm mượt giữ mép trên disparity.

    ``delta``: ngưỡng mép, tính bằng điểm ảnh của ảnh đã thu nhỏ. SDK ghi 20, so với thư viện thật thì là 20/32.
    """
    h, w = Z.shape[0] // 2, Z.shape[1] // 2
    cell = np.sort(Z[: 2 * h, : 2 * w].reshape(h, 2, w, 2).swapaxes(1, 2).reshape(h, w, 4), axis=2)
    n = (cell > 0).sum(axis=2)
    small = np.take_along_axis(cell, np.where(n > 0, 4 - n + (n - 1) // 2, 0)[..., None], axis=2)[..., 0]
    fb = 0.5 * fx * baseline
    d = np.where(small > 0, fb / np.maximum(small, 1e-6), 0.0)
    for _ in range(rounds):
        for a in (d.T, d.T[::-1], d, d[::-1]):                           # ngang đi, về; dọc đi, về: sửa thẳng vào d
            for k in range(1, len(a)):
                both = (a[k] > 0) & (a[k - 1] > 0) & (np.abs(a[k] - a[k - 1]) < delta)
                a[k] = np.where(both, alpha * a[k] + (1 - alpha) * a[k - 1], a[k])
    return np.where(d > 0, fb / np.maximum(d, 1e-6), 0.0).astype(np.float32)
