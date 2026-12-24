"""Mỗi điểm đo được là chỗ DỪNG của một tia: tia đã đi qua chỗ nào thì chỗ đó trống. Dùng chung cho camera và lidar.

Đám mây điểm chỉ cho biết chỗ nào CÓ vật. Hỏi thêm tia thì biết chỗ nào chắc chắn KHÔNG có, và chỗ nào chưa ai nhìn tới.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property

import numpy as np
from scipy.spatial import cKDTree

from .geometry import inv_T, make_T, transform_points


class Beams:
    """Các tia của một vòng quét hay một khung hình: hướng và chỗ dừng (trong trục của cảm biến lúc đó)."""

    def __init__(self, points):
        P = np.asarray(points, dtype=float)
        self.ends = P[np.linalg.norm(P, axis=1) > 1e-3]

    @cached_property
    def directions(self) -> cKDTree:
        return cKDTree(self.ends / np.linalg.norm(self.ends, axis=1)[:, None], balanced_tree=False, compact_nodes=False)


@dataclass(frozen=True)
class RayView:
    """Cảm biến chỉ biết những chỗ có tia đi qua. Giữa hai tia là KHÔNG BIẾT: không phải trống, cũng không phải
    thiếu."""
    sweeps: tuple                         # mỗi vòng quét: (T_cảm biến_base lúc đó, Beams)
    reach: float = 0.01                   # tia đi cách một chỗ không quá mức này (m) thì coi như đã xét chỗ đó

    @classmethod
    def of(cls, points_base, origin_base, most: int = 100_000) -> "RayView":
        """Từ một đám mây điểm bất kỳ và chỗ đặt cảm biến. ``most``: 100 nghìn tia là đủ dày cho mọi camera."""
        P = np.asarray(points_base, dtype=float)
        P = P[:: max(1, len(P) // most)] - np.reshape(origin_base, (1, 3))
        return cls(((make_T(np.eye(3), -np.ravel(origin_base)), Beams(P[np.isfinite(P).all(axis=1)])),))

    def ends(self, points_base) -> np.ndarray:
        """(N, 3): tia đi sát từng điểm nhất DỪNG ở đâu, cùng hệ với ``points_base``; NaN: không tia nào đi sát."""
        P = np.asarray(points_base, dtype=float)
        best, out = np.full(len(P), self.reach), np.full((len(P), 3), np.nan)
        for T, beams in self.sweeps:
            if not len(beams.ends) or not len(P):
                continue
            Q = transform_points(T, P)
            r = np.maximum(np.linalg.norm(Q, axis=1), 1e-6)
            off, k = beams.directions.query(Q / r[:, None], distance_upper_bound=self.reach / r.min())
            near = off * r < best
            best[near] = (off * r)[near]
            out[near] = transform_points(inv_T(T), beams.ends[k[near]])
        return out

    def misses(self, points_base) -> np.ndarray:
        """(N,) bool: không có tia nào đi sát điểm này, nên có vật ở đó cảm biến cũng không thấy."""
        return np.isnan(self.ends(points_base)[:, 0])
