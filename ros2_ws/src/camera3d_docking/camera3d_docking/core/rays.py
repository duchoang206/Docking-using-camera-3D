"""Mỗi điểm đo được là chỗ DỪNG của một tia: tia đã đi qua chỗ nào thì chỗ đó trống. Dùng chung cho camera và lidar.

Đám mây điểm chỉ cho biết chỗ nào CÓ vật. Hỏi thêm tia thì biết chỗ nào chắc chắn KHÔNG có, và chỗ nào chưa ai nhìn tới.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property

import numpy as np
from scipy.spatial import cKDTree

from .cloud import finite_points
from .geometry import inv_T, make_T, transform_points

SEEN, CUT, HIDDEN = 0, 1, 2          # chỗ cuối cùng thấy được là: mép thật; chỗ hình bị cắt; chỗ bị vật gần hơn che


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


def image_axes(points):
    """(3, 3) đổi trục ảnh (x phải, y xuống, z ra trước) sang trục của đám mây một camera, đoán từ chỗ có điểm: driver có
    loại ghi z ra trước, có loại ghi x ra trước. None: không phải kiểu nào."""
    if not len(points):
        return None
    m = np.median(points, axis=0)
    k = int(np.abs(m).argmax())
    if m[k] <= 0 or k == 1 or np.mean(np.asarray(points)[:, k] > 0) < 0.99:
        return None
    return np.eye(3) if k == 2 else np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


class SideLimits:
    """Mép vừa thấy là mép vật, hay chỉ là chỗ hình bị cắt, chỗ bị vật khác đứng trước che?

    Camera stereo luôn mù một dải ở mép trái ảnh, rộng đúng bằng khoảng cách hai ống kính ĐO NGAY TẠI VẬT (D435: 5 cm).
    Vật càng gần thì dải đó chiếm càng nhiều ảnh, trong khi nền ở xa vẫn thấy tới sát mép, nên giới hạn chung của cả ảnh
    không cho biết vật có bị cắt không. Dấu hiệu chắc chắn: cạnh mép thật, cùng hàng ảnh, phải thấy được thứ ở phía sau.
    Thấy thứ gần hơn trước (cái cột, chân người) thì mép thật còn nằm khuất sau nó.

    ``R_base_optical``: hướng camera, để biết điểm nào cùng một hàng ảnh. Bỏ trống thì chỉ xét được giới hạn chung.
    """
    CELL = 0.02        # cỡ ô khi đếm điểm, theo X/Z và Y/Z: 4 đến 9 điểm ảnh
    STRIP = 0.15       # m: mép ảnh cách mép vật quá mức này thì không camera stereo nào mù rộng tới thế, khỏi phải nghi

    def __init__(self, points_base, camera_pos_base, R_base_optical=None):
        P = finite_points(points_base)
        P = P[:: max(1, len(P) // 40_000) | 1]                       # bước lẻ: không rơi mãi vào cùng một cột ảnh
        self.cam, self._first = np.reshape(camera_pos_base, (1, 3)).astype(float), None
        if R_base_optical is None:                                  # coi như nhìn ngang, về phía có điểm
            x, y = (P[:, :2] - self.cam[:, :2]).mean(axis=0) if len(P) else (1.0, 0.0)
            c, s = np.array([x, y]) / max(np.hypot(x, y), 1e-9)
            self._axes = np.array([[s, 0.0, c], [-c, 0.0, s], [0.0, -1.0, 0.0]])
        else:
            R = np.asarray(R_base_optical, dtype=float)
            k = 1 if abs(R[2, 1]) >= abs(R[2, 0]) else 0             # trục ảnh gần phương thẳng đứng nhất
            self._axes = np.c_[R[:, 1 - k], -np.sign(R[2, k]) * R[:, k], R[:, 2]]       # ngang ảnh, xuống, ra trước
        u, v, z = self._project(P)
        ok = (z > 0) & (np.abs(u) < 5.0) & (np.abs(v) < 5.0)
        u, v = u[ok], v[ok]
        self.known = len(u) > 100
        if not self.known:
            return
        self.lo, self.hi, self.top = float(u.min()), float(u.max()), -np.inf
        if R_base_optical is None:
            return
        self.top = float(v.min())
        i, j = np.floor(v / self.CELL).astype(int), np.floor(u / self.CELL).astype(int)
        self._row0, self._left = i.min(), j.min()
        shape = i.max() - self._row0 + 1, j.max() - self._left + 1
        cell = (i - self._row0) * shape[1] + j - self._left
        n = np.bincount(cell, minlength=shape[0] * shape[1]).reshape(shape)
        seen = n >= 0.4 * np.median(n[n > 0])                        # vài điểm lạc trong dải mù thì chưa phải là thấy
        self._cells = cell, z[ok], n, seen
        none = ~seen.any(axis=1)
        self._first = np.where(none, np.inf, (self._left + seen.argmax(axis=1)) * self.CELL)
        self._last = np.where(none, -np.inf, (self._left + shape[1] - seen[:, ::-1].argmax(axis=1)) * self.CELL)

    def _project(self, P):
        q = (np.asarray(P, dtype=float) - self.cam) @ self._axes
        z = np.maximum(q[:, 2], 1e-6)
        return q[:, 0] / z, q[:, 1] / z, q[:, 2]

    def cuts(self, one_side, other_side):
        """Hai mép thấy được trên cùng những hàng đó, mỗi mép (N, 3) trong base_link: hai mảng (N,) ``SEEN`` (mép thật),
        ``CUT`` hay ``HIDDEN``."""
        a, b = self._project(one_side), self._project(other_side)
        if not self.known:
            return np.full(len(a[0]), CUT), np.full(len(b[0]), CUT)
        low = a[0] < b[0]
        return tuple(np.where(self._cut(*k, on), CUT, np.where(self._hidden(*k, on), HIDDEN, SEEN))
                     for k, on in ((a, low), (b, ~low)))

    def _cut(self, u, v, z, low):
        room = np.where(low, u - self.lo, self.hi - u)               # tới mép ảnh
        cut = (room < self.CELL) | (v - self.top < self.CELL)
        if self._first is None:
            return cut
        i = np.floor(v / self.CELL).astype(int) - self._row0 + 1       # hàng ngay dưới, để không nhìn qua phía trên vật
        i = np.clip(i, 0, len(self._first) - 1)
        beyond = np.where(low, u - self._first[i], self._last[i] - u)        # tới chỗ xa nhất còn thấy trên hàng đó
        return cut | ((room * z < self.STRIP) & (beyond < 2 * self.CELL))

    @cached_property
    def _depths(self):
        """Độ sâu ở từng ô ảnh: một phần tư số điểm gần hơn mức đầu, một phần tư xa hơn mức sau (khỏi vướng điểm lạc)."""
        cell, z, n, seen = self._cells
        top = 2.0 * z.max()
        z = np.sort(cell + z / top) % 1.0 * top                      # xếp theo ô, trong một ô thì gần trước xa sau
        first = (np.cumsum(n) - n.ravel()).reshape(n.shape)
        near, far = np.full(n.shape, np.inf), np.zeros(n.shape)
        near[seen], far[seen] = z[(first + n // 4)[seen]], z[(first + n - 1 - n // 4)[seen]]
        return near, far

    def _hidden(self, u, v, z, low):
        """Đi từ mép ra ngoài trên cùng hàng ảnh: gặp thứ gần hơn vật trước khi gặp thứ ở phía sau thì mép bị che."""
        if self._first is None or not len(z):
            return np.zeros(len(z), bool)
        near, far = self._depths
        out = np.arange(int(self.STRIP / z.min() / self.CELL) + 2)
        i = np.clip(np.floor(v / self.CELL).astype(int) - self._row0, 0, near.shape[0] - 1)[:, None]
        j = np.floor(u / self.CELL).astype(int)[:, None] - self._left + np.where(low, -1, 1)[:, None] * out
        z, inside = z[:, None], (j >= 0) & (j < near.shape[1])
        j = j.clip(0, near.shape[1] - 1)
        noise = np.maximum(0.05, 0.04 * z ** 2)                      # nhiễu stereo tăng theo bình phương khoảng cách
        before, behind = inside & (near[i, j] < z - noise), inside & (far[i, j] > z + noise)
        return (np.where(before.any(axis=1), before.argmax(axis=1), len(out))
                < np.where(behind.any(axis=1), behind.argmax(axis=1), len(out)))
