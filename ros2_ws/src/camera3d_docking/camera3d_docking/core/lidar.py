"""Point cloud từ LIDAR (3D nhiều tia, 3D quét không lặp kiểu Livox, 2D) -> cùng bộ nhận dạng với camera.

    pipe = LidarPipeline(template, MODELS["3d-16"], mount)
    pipe.update(LidarFrame(points, stamp, times), odom)     # mỗi vòng quét; odom: OdomBuffer, hoặc bỏ trống
    pipe.coordinates(odom.at(now), now)                     # từ đây trở đi giống hệt camera

Lidar cho sẵn tọa độ (x, y, z) nên bỏ được bước ảnh độ sâu -> điểm, nhưng có thêm năm việc:
1. Trục: lidar dùng x tới trước, y trái, z lên; camera dùng trục quang học.      -> ``LidarFrame.cloud``
2. Một vòng quét mất ~0.1 s, robot đang chạy thì đám mây bị kéo méo.             -> ``deskew``
3. Thưa: 16 tia cách nhau 2°, ở cự ly 1.5 m là 5 cm mới có một hàng điểm.        -> ``ScanBuffer``
4. Nhiễu 1-3 cm mỗi điểm dù gần hay xa.                                          -> ``average_rays``
5. Lidar 2D chỉ thấy MỘT lát cắt ngang của vật, không thấy sàn.                  -> ``slice_at``
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial import cKDTree

from .calibration import Mount, average, find_floor, seat
from .cloud import crop_box_mask, voxel_downsample
from .estimator import EstimatorParams, Status
from .geometry import R_LINK_FROM_OPTICAL, T_from_xyz_yaw, inv_T, make_T, pose2d, transform_points, wrap_angle
from .pipeline import DockingPipeline
from .rays import Beams, RayView
from .registration import icp_point_to_plane
from .shapes import raycast_boxes
from .template import Template


@dataclass(frozen=True)
class LidarModel:
    """Đặc tính một loại lidar. ``elevations``: góc đứng của từng tia (độ), 0 = nằm ngang.

    ``fov``: (thấp nhất, cao nhất) độ của loại quét không lặp; khi đó mỗi vòng có ``rays`` tia rải đều.
    """
    elevations: tuple = (0.0,)
    fov: tuple | None = None
    rays: int = 0
    azimuth_step: float = 0.2             # độ
    azimuth_range: float = 360.0          # độ, đối xứng quanh trục x
    noise: float = 0.01                   # độ lệch chuẩn cự ly của MỖI điểm (m)
    min_range: float = 0.3
    max_range: float = 30.0
    period: float = 0.1                   # thời gian một vòng quét (s)

    @property
    def planar(self) -> bool:
        return self.fov is None and len(self.elevations) == 1


MODELS = {
    "3d-16": LidarModel(tuple(np.arange(-15.0, 16.0, 2.0)), noise=0.015, min_range=0.4),
    "3d-32": LidarModel(tuple(np.arange(-16.0, 16.0, 1.0)), noise=0.010),
    "livox": LidarModel(fov=(-7.0, 52.0), rays=20000, noise=0.015, min_range=0.1),
    "2d": LidarModel(azimuth_step=0.25, azimuth_range=270.0, noise=0.010, min_range=0.1, period=0.05),
}


# --------------------------------------------------------------------------- một vòng quét
@dataclass
class LidarFrame:
    """Một vòng quét (hoặc vài vòng đã gộp), thay cho ``DepthFrame`` trong ``DockingPipeline``."""
    points: np.ndarray                    # (N, 3) m trong trục của lidar: x tới trước, y trái, z lên
    stamp: float                          # thời điểm của khung, cùng đồng hồ với odometry (s)
    times: np.ndarray | None = None       # (N,) lúc đo từng điểm trừ ``stamp`` (s); thiếu thì không khử méo được
    planar: bool = False                  # lidar 2D
    seq: int = 0
    sweeps: tuple = ()                    # các vòng đã gộp: (T_lidar lúc đó ← bây giờ, Beams); ScanBuffer điền

    @classmethod
    def from_scan(cls, ranges, angle_min: float, angle_step: float, stamp: float, range_min: float = 0.05,
                  range_max: float = 30.0, time_step: float = 0.0, seq: int = 0) -> "LidarFrame":
        """Lidar 2D: dãy cự ly theo góc (rad), như ``sensor_msgs/LaserScan``. ``stamp``: lúc đo tia ĐẦU."""
        r = np.asarray(ranges, dtype=float)
        k = np.flatnonzero(np.isfinite(r) & (r >= range_min) & (r <= range_max))
        a = angle_min + k * angle_step
        P = np.c_[r[k] * np.cos(a), r[k] * np.sin(a), np.zeros(len(k))]
        return cls(P, stamp, k * time_step if time_step else None, True, seq)

    def cloud(self, stride: int = 1, min_range: float = 0.0, max_range: float = 6.0) -> np.ndarray:
        """Điểm (M, 3) float32 trong trục quang học, như ``DepthFrame.cloud``."""
        P = np.asarray(self.points, dtype=np.float32)[::stride]
        r2 = np.einsum("ij,ij->i", P, P)
        with np.errstate(invalid="ignore"):
            P = P[(r2 > max(min_range, 1e-3) ** 2) & (r2 <= max_range ** 2)]
        return P @ R_LINK_FROM_OPTICAL.astype(np.float32)

    def view(self, T_base_optical) -> RayView:
        """Tia đã đi qua những chỗ nào, khi lidar gắn ở ``T_base_optical``."""
        T_lidar_base = make_T(R_LINK_FROM_OPTICAL, (0.0, 0.0, 0.0)) @ inv_T(np.asarray(T_base_optical, dtype=float))
        sweeps = self.sweeps or ((np.eye(4), Beams(self.points)),)
        return RayView(tuple((T @ T_lidar_base, beams) for T, beams in sweeps))


# --------------------------------------------------------------------------- khử méo, gộp vòng quét
TIME_FIELDS = ("time", "t", "timestamp", "time_stamp", "offset_time")       # tên trường giờ của từng điểm, tùy hãng


def point_times(values, stamp: float | None = None) -> np.ndarray | None:
    """Giờ đo của từng điểm -> giây so với ``stamp`` (bỏ trống: so với điểm cuối). None: không hiểu được.

    Velodyne ghi giây, Ouster ghi nano giây từ đầu vòng; Livox, Hesai, RoboSense ghi giờ tuyệt đối. Không hãng nào ghi
    kèm đơn vị, nhưng một vòng quét dài 0.01-1 s nên nhìn khoảng cách giữa điểm đầu và điểm cuối là biết.
    """
    t = np.asarray(values, dtype=float)
    span = np.ptp(t) if len(t) and np.isfinite(t).all() else 0.0
    units = (1.0, 0.0), (1e-3, 10.0), (1e-6, 1e4), (1e-9, 1e7)
    unit = next((u for u, least in units if least < span < 1.0 / u), None)
    if unit is None:
        return None
    t = t * unit
    if np.abs(t).max() >= 1.0:                   # giờ tuyệt đối; đồng hồ của lidar có khi khác hẳn đồng hồ máy tính
        same = stamp is not None and abs(t.max() - stamp) < 1.0
        t = t - (stamp if same else t.max())
    return t


def deskew(frame: LidarFrame, odom, mount: Mount) -> LidarFrame:
    """Đưa mỗi điểm về chỗ nó phải ở nếu cả vòng quét được đo cùng lúc ``frame.stamp``.

    ``odom``: ``OdomBuffer``. Quay 0.5 rad/s mà không khử thì cuối vòng quét lệch 2.9° (7 cm ở cự ly 1.5 m).
    Thiếu ``times`` hoặc odometry thì trả nguyên khung: khi đó phải cho robot đi chậm hoặc đứng lại để đo.
    """
    if frame.times is None or not len(frame.points):
        return frame
    knots = np.linspace(float(frame.times.min()), float(frame.times.max()), 11)
    path, now = [odom.at(frame.stamp + t) for t in knots], odom.at(frame.stamp)
    if now is None or any(p is None for p in path):
        return frame
    X = np.array(path)
    x, y = np.interp(frame.times, knots, X[:, 0]), np.interp(frame.times, knots, X[:, 1])
    yaw = np.interp(frame.times, knots, np.unwrap(X[:, 2]))
    T = mount.T_base_link()
    B, c, s = transform_points(T, np.asarray(frame.points, dtype=float)), np.cos(yaw), np.sin(yaw)
    fixed = np.c_[x + c * B[:, 0] - s * B[:, 1], y + s * B[:, 0] + c * B[:, 1], B[:, 2]]
    T_fixed_lidar = T_from_xyz_yaw(now[0], now[1], 0.0, now[2]) @ T
    return replace(frame, points=transform_points(inv_T(T_fixed_lidar), fixed), times=None)


def average_rays(points, noise: float, cell_deg: float = 0.5) -> np.ndarray:
    """Các điểm nhìn từ lidar theo cùng một hướng (trong ``cell_deg``) và cùng nằm trên một mặt -> một điểm.

    Nhiễu lidar chỉ nằm dọc tia, nên lấy trung bình dọc tia là khử đúng chỗ: 20 điểm thì nhiễu còn 1/4.5. Không
    làm bước này thì những điểm nhô ra trước kéo cả vật lại gần hơn thật ~1.5 cm. Cự ly trong một ô nhảy quá
    3 lần nhiễu là hai vật khác nhau (mép vật và nền phía sau): không trộn vào nhau. Mặt nào chỉ có dưới 1/5 số tia
    của ô thì bỏ: đó là tia trúng nửa mép vật nửa nền, cho một điểm lơ lửng ở giữa.
    """
    P = np.asarray(points, dtype=float)
    r = np.linalg.norm(P, axis=1)
    P, r = P[r > 1e-3], r[r > 1e-3]
    if not len(P):
        return P
    cell = math.radians(cell_deg)
    az = np.round(np.arctan2(P[:, 1], P[:, 0]) / cell).astype(np.int64)
    el = np.round(np.arcsin(P[:, 2] / r) / cell).astype(np.int64)
    key = (az * 100000 + el) << 20 | np.minimum(r * 5e3, 2 ** 20 - 1).astype(np.int64)   # ô, rồi cự ly (0.2 mm)
    order = np.argsort(key)                                 # một khóa số nguyên: nhanh gấp mấy lần xếp hai khóa
    key, r = key[order] >> 20, r[order]
    other = np.r_[True, np.diff(key) != 0]                  # sang ô khác
    first = np.flatnonzero(other | np.r_[False, np.diff(r) > 3.0 * noise])
    count = np.diff(np.r_[first, len(r)])
    rays = np.diff(np.r_[np.flatnonzero(other), len(r)])[np.cumsum(other)[first] - 1]
    return (np.add.reduceat(P[order], first, axis=0) / count[:, None])[5 * count >= rays]


class ScanBuffer:
    """Gộp ``scans`` vòng quét gần nhất thành một đám mây dày và ít nhiễu, đặt theo odometry.

    Chỉ gộp vùng làm việc (5 m phía trước, 2.5 m mỗi bên) cho kịp 10 vòng mỗi giây; ngoài vùng đó giữ nguyên vòng
    mới nhất. ``rear``: làm việc ở phía sau xe.
    """

    def __init__(self, mount: Mount, scans: int = 10, noise: float = 0.015, max_age: float = 2.0, rear: bool = False):
        self.T_base_lidar, self.noise = mount.T_base_link(), noise
        self.items, self.max_age = deque(maxlen=max(1, int(scans))), max_age
        self.ahead = -1.0 if rear else 1.0

    def clear(self) -> None:
        self.items.clear()

    def add(self, frame: LidarFrame, odom=None) -> LidarFrame:
        """``odom`` = (x, y, yaw) của robot lúc ``frame.stamp``, bỏ trống: robot đứng yên. Trả khung gộp, tính theo
        chỗ đứng hiện tại."""
        T = self.T_base_lidar
        if odom is not None:
            T = T_from_xyz_yaw(odom[0], odom[1], 0.0, odom[2]) @ T
        P = np.asarray(frame.points, dtype=float)
        B = transform_points(self.T_base_lidar, P)
        x = self.ahead * B[:, 0]
        near = (x > 0.0) & (x < 5.0) & (np.abs(B[:, 1]) < 2.5)
        self.items.append((frame.stamp, T, P[near], Beams(P)))
        while frame.stamp - self.items[0][0] > self.max_age:
            self.items.popleft()
        merged = np.vstack([transform_points(inv_T(T) @ T_old, p) for _, T_old, p, _ in self.items])
        return replace(frame, points=np.r_[average_rays(merged, self.noise, 0.25 if frame.planar else 0.5), P[~near]],
                       times=None, sweeps=tuple((inv_T(T_old) @ T, beams) for _, T_old, _, beams in self.items))


class LidarOdometry:
    """Robot đã đi tới đâu, chỉ nhờ lidar: khớp vòng quét mới vào các mặt đứng đã thấy, nhìn từ trên xuống.

    Dùng khi không có odometry từ bánh xe, để khử méo và gộp được các vòng quét cả lúc đang chạy. Các vòng đều so với
    cùng một vòng gốc nên đứng yên thì không trôi; đi quá 0.5 m hoặc 15° mới lấy vòng gốc khác.

    Khử méo cần tốc độ, mà tốc độ lại tính từ vòng quét đã khử méo. Đoán sai tốc độ thì các điểm đo lúc đầu và cuối
    vòng lệch về hai phía ngược nhau, còn chỗ đứng ở GIỮA vòng vẫn đúng: vì vậy tốc độ tính từ các chỗ đứng giữa vòng.
    """
    REACH = 30.0                          # m; xa hơn thì bỏ

    def __init__(self, mount: Mount, noise: float = 0.015):
        self.mount, self.noise = mount, noise
        self.reset()

    def reset(self) -> None:
        self.pose, self.speed, self.stamp = np.zeros(3), np.zeros(3), 0.0       # lúc cuối vòng quét mới nhất
        self._key = self._middle = None   # vòng gốc; (thời điểm, chỗ đứng) giữa vòng quét mới nhất
        self.known = True                 # False: xung quanh không đủ để biết, đang coi như đứng yên

    def at(self, stamp: float):
        """(x, y, yaw) dự đoán: từ vòng quét cuối vẫn đi với tốc độ lúc đó."""
        return tuple(self.pose + self.speed * (stamp - self.stamp))

    def _walls(self, sweep: LidarFrame) -> np.ndarray:
        """Vòng quét nhìn từ trên xuống, bỏ mặt sàn (vòng điểm trên sàn đi theo lidar nên trông như chưa hề dời chỗ),
        chừa chỗ cho vị trí lắp khai sai 1°."""
        P = transform_points(self.mount.T_base_link(), np.asarray(sweep.points, dtype=float))
        r = np.hypot(P[:, 0], P[:, 1])
        P = P[(r < self.REACH) & (sweep.planar | (P[:, 2] > 0.03 + 0.02 * r))]
        return voxel_downsample(P * (1.0, 1.0, 0.0), 0.05)[0][:, :2]

    def add(self, frame: LidarFrame) -> tuple:
        """(vòng quét đã khử méo, (x, y, yaw) của xe lúc ``frame.stamp`` tính từ chỗ bắt đầu). Chỗ đứng None: xung quanh
        khác hẳn các vòng trước (bị che, bị bưng đi chỗ khác), từ vòng sau tính lại từ 0."""
        timed = frame.times is not None and len(frame.times)
        lag = -0.5 * float(frame.times.min() + frame.times.max()) if timed else 0.0
        last, guess = self.pose, np.array(self.at(frame.stamp))
        self.pose, self.stamp = guess, frame.stamp
        sweep = deskew(frame, self, self.mount)
        P = self._walls(sweep)
        if self._key is None or not len(P):
            self.pose, self._middle = last, (frame.stamp - lag, last)
            self._key = _Walls(P, last) if len(P) else None
            return sweep, tuple(last)
        x, H, fits = self._key.match(P, guess, self.noise)
        if not fits:
            self.reset()
            return frame, None
        self.known = x is not None
        if not self.known:
            self.pose, self.speed, self._middle = last, np.zeros(3), (frame.stamp - lag, last)
            self._key = _Walls(self._walls(frame), last)
            return frame, tuple(last)
        used, (t, before) = self.speed, self._middle
        step, dt = x - lag * used - before, frame.stamp - lag - t
        step[2] = wrap_angle(step[2])
        # Chưa đủ bằng chứng là đã dời chỗ thì coi như đứng yên, để không trôi theo nhiễu.
        if (np.abs(step) < (0.003, 0.003, math.radians(0.1))).all() or step @ H @ step < 16.0 * self.noise ** 2:
            step = np.zeros(3)
        self.speed, self._middle = step / dt if 0.0 < dt < 0.5 else np.zeros(3), (frame.stamp - lag, before + step)
        self.pose = before + step + lag * self.speed
        if (np.abs(self.speed - used) * lag > (0.002, 0.002, math.radians(0.1))).any():
            sweep = deskew(frame, self, self.mount)          # khử méo lại bằng tốc độ vừa đo được
        gone = self.pose - self._key.pose
        if math.hypot(gone[0], gone[1]) > 0.5 or abs(gone[2]) > math.radians(15.0):
            self._key = _Walls(self._walls(sweep), self.pose)
        return sweep, tuple(self.pose)


class _Walls:
    """Các đoạn tường, mặt hộp, chân kệ... nhìn từ trên xuống: từng điểm kèm pháp tuyến."""

    def __init__(self, P, pose):
        self.pose = np.array(pose)
        P = _placed(P, pose)
        near = P[cKDTree(P).query(P, k=min(12, len(P)))[1]]
        M = near.mean(axis=1)
        X = near - M[:, None]
        a, b, c = np.einsum("nk,nk->n", X[..., 0], X[..., 0]), np.einsum("nk,nk->n", X[..., 0], X[..., 1]), np.einsum(
            "nk,nk->n", X[..., 1], X[..., 1])
        half = np.hypot(0.5 * (a - c), b)
        line = 0.5 * (a + c) - half < 0.2 * (0.5 * (a + c) + half)          # xếp thành đường thẳng, không phải đám
        turn = 0.5 * np.arctan2(2.0 * b, a - c)
        self.points, self.normals = M[line], np.c_[-np.sin(turn), np.cos(turn)][line]
        self.tree = cKDTree(self.points) if line.any() else None

    def match(self, P, guess, noise: float):
        """(pose, thông tin 3x3, có khớp không) khi đặt ``P`` (hệ của xe) vào các mặt này. Pose None: khớp, nhưng các
        mặt thấy được không đủ hướng để biết xe dời bao nhiêu (hành lang trơn, chỉ một bức tường)."""
        x = np.array(guess, dtype=float)
        if self.tree is None:
            return None, None, True
        for reach in (0.4, 0.3, 0.2, 0.15, 0.1, 0.1, 0.1, 0.1):
            limit = max(3.0 * noise, 0.3 * reach)
            W = _placed(P, x)
            d, k = self.tree.query(W, distance_upper_bound=reach)
            ok = np.isfinite(d)
            W, N = W[ok], self.normals[k[ok]]
            e = np.einsum("ij,ij->i", N, W - self.points[k[ok]])
            J = np.c_[N, N[:, 1] * (W[:, 0] - x[0]) - N[:, 0] * (W[:, 1] - x[1])]
            w = 1.0 / (1.0 + (e / limit) ** 2)
            H = J.T @ (w[:, None] * J)
            x = x - np.linalg.solve(H + 1e-3 * np.eye(3), J.T @ (w * e))
        if np.count_nonzero(np.abs(e) < limit) < 0.5 * len(P):
            return None, None, False
        # Hướng yếu nhất cũng phải có từ 4% số điểm làm chứng. Trong hành lang trơn, riêng cái pallet phía trước chỉ
        # được ~2% và khớp nhầm hàng khối gỗ trước với hàng sau tới 6 cm. Tính quanh chỗ có điểm, không phải quanh xe:
        # lidar chỉ nhìn được phía trước thì xe xoay quanh chỗ đó bao nhiêu cũng không làm nhòe đám mây gộp.
        D = W - W.mean(axis=0)
        J[:, 2] = (N[:, 1] * D[:, 0] - N[:, 0] * D[:, 1]) / math.sqrt(np.mean(np.sum(D * D, axis=1)) + 1e-9)
        weakest = np.linalg.eigvalsh(J.T @ (w[:, None] * J))[0]
        return (x if weakest >= max(10.0, 0.04 * len(P)) else None), H, True


def _placed(P, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return P @ np.array([[c, s], [-s, c]]) + pose[:2]


# --------------------------------------------------------------------------- bộ nhận dạng cho lidar
def facing_robot(template: Template) -> Template:
    """Bỏ các mặt quay lưng về robot: không bao giờ thấy được, mà chân xe đẩy dày 5 cm thì điểm mặt trước với nhiễu
    lidar rất dễ khớp nhầm sang mặt sau. Giữ cùng mẫu gốc để những gì đã tính cho nó dùng lại được."""
    if getattr(template, "_facing", None) is None:
        seen = template.normals[:, 0] < 0.7
        template._facing = Template(template.points[seen], template.normals[seen], name=template.name,
                                    meta=dict(template.meta))
    return template._facing


def slice_at(template: Template, z: float, z_out: float | None = None, half: float = 0.012) -> Template:
    """Lát cắt ngang của vật ở độ cao ``z``: đúng những gì lidar 2D gắn ở độ cao đó nhìn thấy."""
    P, N = template.points, template.normals
    keep = (np.abs(P[:, 2] - z) <= half) & (np.abs(N[:, 2]) < 0.7)
    if keep.sum() < 10:
        lo, hi = 1000 * P[:, 2].min(), 1000 * P[:, 2].max()
        raise ValueError(f"Lidar 2D quét ở độ cao {1000 * z:.0f} mm, còn vật cao từ {lo:.0f} đến {hi:.0f} mm. "
                         "Gắn lidar ngang tầm một mặt đứng của vật, hoặc sửa lại độ cao đã khai")
    P, N = P[keep].copy(), N[keep].copy()
    P[:, 2], N[:, 2] = z if z_out is None else z_out, 0.0
    _, first = np.unique(np.round(np.c_[P[:, :2], N[:, :2]], 3), axis=0, return_index=True)
    return Template(P[first], N[first], name=template.name, meta=dict(template.meta))


def tuned(template: Template, model: LidarModel, mount: Mount, params: EstimatorParams | None = None,
          rear: bool = False):
    """(mẫu, vị trí lắp, tham số) của ``DockPoseEstimator`` chỉnh cho một loại lidar.

    Lidar 2D: vật được cắt ở đúng độ cao tia quét, bỏ cân bằng sàn (không thấy sàn). Phải gắn lidar nằm ngang.
    ``rear``: vật ở phía sau xe, bộ nhận dạng chạy trong hệ quay 180°.
    """
    p = params or EstimatorParams.for_object(template)
    template = facing_robot(template)
    p.min_range, p.wide_view = model.min_range, model.azimuth_range > 180.0
    T = T_from_xyz_yaw(0.0, 0.0, 0.0, math.pi if rear else 0.0) @ mount.T_base_link()
    p.up = tuple(T[:3, 2])
    p.roi_min = (min(p.roi_min[0], max(0.0, T[0, 3]) + model.min_range), *p.roi_min[1:])     # từ chỗ gần nhất đo được
    p.icp.inlier_dist = max(p.icp.inlier_dist, 2.5 * model.noise)      # ngưỡng phải rộng hơn nhiễu của cảm biến
    p.quality.max_rmse = max(p.quality.max_rmse, 1.3 * model.noise)
    p.icp.cov_inflation = 9.0             # nhiễu lidar độc lập từng điểm, không dính chùm như camera stereo
    p.search.top_k = 40                   # rồi chọn lại bằng tia (``front_support``)
    if model.planar:
        tilt = math.degrees(math.acos(min(1.0, abs(T[2, 2]))))
        if tilt > 5.0:
            raise ValueError(f"Lidar 2D phải gắn nằm ngang, đang khai nghiêng {tilt:.0f}°")
        z = 0.02 * (math.floor(mount.z / 0.02 + 1e-6) + 0.5)           # giữa một hàng cao 2 cm của mẫu
        template = slice_at(template, mount.z, z)
        hung = math.cos(math.radians(mount.roll_deg)) < 0.0             # treo ngược: trái, phải đổi chỗ
        mount = Mount(mount.x, mount.y, z, 180.0 if hung else 0.0, 0.0, mount.yaw_deg)
        p.floor_leveling, p.icp.dof, p.search.n_bands, p.search.top_k = False, "xy_yaw", 1, 8
        p.voxel_size = min(p.voxel_size, 0.01)
        p.icp.side_margin = 0.03                                       # vách hàng kề cách 5 cm nhiều điểm hơn cả vật
        p.roi_min, p.roi_max = (*p.roi_min[:2], z - 0.05), (*p.roi_max[:2], z + 0.05)
        p.min_scene_points, p.icp.min_corr = 8, 6                      # chân xe đẩy 5 cm cách 2 m: 3-4 điểm mỗi chân
        p.quality.min_front = 0.6                                      # thấy cả hai chân, hoặc 2 trong 3 khối gỗ
    return template, mount, p


class LidarPipeline(DockingPipeline):
    """``DockingPipeline`` nhận thẳng từng vòng quét của lidar: khử méo, gộp ``scans`` vòng rồi đo.

    ``options`` như của ``DockingPipeline``. Lidar quay cả vòng thì lắp xoay hướng nào cũng được: vật được tìm ở phía
    xe tiến tới (``backward``: phía sau).
    """

    def __init__(self, template: Template, model: LidarModel, mount: Mount, scans: int = 10,
                 params: EstimatorParams | None = None, **options):
        if options.get("rear") is None and model.azimuth_range > 180.0:
            options["rear"] = bool(options.get("backward", False))
        rear = options.get("rear")
        if rear is None:
            rear = math.cos(math.radians(mount.yaw_deg)) < 0.0
        self.mount, self.merge, self.cloud = mount, ScanBuffer(mount, scans, model.noise, rear=rear), None
        self.own, self._external, self._found = LidarOdometry(mount, model.noise), None, False
        template, mount, params = tuned(template, model, mount, params, rear)
        super().__init__(template, mount, params=params, **options)

    def reset(self) -> None:
        super().reset()
        self.merge.clear()
        self.own.reset()

    def update(self, frame: LidarFrame, odom=None, stride: int = 1):
        """``odom``: ``OdomBuffer`` (khử méo được), hoặc pose lúc ``frame.stamp``; bỏ trống thì tự tính bằng
        ``LidarOdometry``. Khung đã qua ``ScanBuffer`` thì giữ nguyên."""
        pose = odom.at(frame.stamp) if hasattr(odom, "at") else odom
        if frame.sweeps:
            return self._measure(frame, pose, stride)
        if (pose is not None) != self._external:             # vừa có hoặc vừa mất odometry: gốc tọa độ khác nhau
            self._external = pose is not None
            self.merge.clear()
            self.own.reset()
        if pose is not None:
            sweep = deskew(frame, odom, self.mount) if pose is not odom else frame
            return self._measure(self.merge.add(sweep, pose), pose, stride)
        sweep, where = self.own.add(frame)
        if where is None:
            self.merge.clear()
        det, items = self._measure(self.merge.add(sweep, where), None, stride), self.merge.items
        if det.status == Status.OK:
            stale = self._elsewhere(det, sweep)
        else:                                                # có khi xe đang chạy mà không biết, nên đám mây bị nhòe
            stale = not self.own.known and (self._found or len(items) == items.maxlen)
        if stale and len(items) > 1:
            self.merge.clear()
            det = self._measure(self.merge.add(sweep, where), None, stride)
        self._found = det.status == Status.OK
        return det

    def _measure(self, merged: LidarFrame, pose, stride: int):
        self.cloud = merged                                  # đám mây đang dùng để đo, cho giao diện vẽ ra
        return super().update(merged, pose, stride)

    def _elsewhere(self, det, sweep: LidarFrame) -> bool:
        """Vòng quét mới nhất thấy vật ở chỗ khác với đám mây đã gộp: vật bị dời, hoặc xe đang chạy mà không biết."""
        est, p = self.estimator, self.estimator.params
        T = est.leveling_T @ self.T_est_opt
        S = transform_points(T, sweep.cloud())
        S = S[crop_box_mask(S, p.roi_min, p.roi_max)]
        r = icp_point_to_plane(S, est.template, det.T_base_obj, p.icp, nn=est.nn, camera_pos_base=T[:3, 3], dense=S)
        if r.n_corr < p.icp.min_corr or abs(r.width_error) > p.quality.max_extra_width:     # một vòng: nhiễu, thưa
            return False
        d = np.subtract(pose2d(r.T_base_obj), pose2d(det.T_base_obj))
        d[2] = wrap_angle(d[2])
        return bool((math.hypot(d[0], d[1]) > 0.02 or abs(d[2]) > math.radians(1.5))
                    and d @ np.linalg.solve(r.cov_xyyaw / p.icp.cov_inflation, d) > 16.0)


def calibrate_lidar(sweeps, template: Template, model: LidarModel, object_pose, height: float | None = None,
                    scans: int = 10):
    """Như ``calibration.calibrate`` nhưng từ các vòng quét lúc xe đứng yên, cứ ``scans`` vòng tính một lần.

    Lidar 2D không thấy sàn nên phải cho ``height``, độ cao tia quét. Lidar nhìn cả vòng gắn xoay hướng nào cũng được.
    """
    rows, skipped = [], []
    for k in range(0, max(1, len(sweeps) - scans + 1), scans):
        group = sweeps[k:k + scans]
        floor = (0.0, 0.0, height) if model.planar else find_floor(np.vstack([f.points for f in group]))
        if floor is None:
            skipped.append("không thấy mặt sàn")
            continue
        for turn in (0.0, 180.0, 90.0, -90.0) if model.azimuth_range > 180.0 else (0.0,):
            mount = Mount(0.0, 0.0, floor[2], math.degrees(floor[0]), math.degrees(floor[1]), turn)
            merge = ScanBuffer(mount, scans, model.noise)
            for f in group:
                merged = merge.add(f)
            det = LidarPipeline(template, model, mount, scans).update(merged)
            if det.status == Status.OK:
                x, y, z, roll, pitch, yaw = seat(object_pose, det.T_base_obj, floor)
                rows.append((x, y, z, roll, pitch, yaw + math.radians(turn)))
                break
        else:
            skipped.append(f"{det.status.value}: {det.message}")
    return average(rows, skipped)


# --------------------------------------------------------------------------- lidar ảo
def _beams(model: LidarModel, rng):
    """Hướng các tia (N, 3) trong trục lidar và thời điểm đo so với cuối vòng (N,), xếp theo từng tia đứng."""
    if model.fov is not None:
        half = math.radians(0.5 * model.azimuth_range)
        az = rng.uniform(-half, half, model.rays)
        el = np.arcsin(rng.uniform(*np.sin(np.radians(model.fov)), model.rays))
        t = rng.uniform(-model.period, 0.0, model.rays)
    else:
        half = 0.5 * model.azimuth_range
        a, e = np.meshgrid(np.arange(-half, half, model.azimuth_step), model.elevations)
        az, el = np.radians(a.ravel()), np.radians(e.ravel())
        t = (a.ravel() - half) / 360.0 * model.period
    return np.c_[np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], t


def _to_surface(origin, D, points, gap: float) -> np.ndarray:
    """Cự ly từng tia tới bề mặt cho bằng các điểm cách nhau ``gap``: vật quét, bản vẽ CAD không có khối hộp nào."""
    V = points - origin
    r = np.linalg.norm(V, axis=1)
    off, k = cKDTree(V / r[:, None]).query(D, k=8, distance_upper_bound=gap / r.min())
    R = np.r_[r, np.inf][k]
    with np.errstate(invalid="ignore"):
        return np.where(off * R <= gap, R, np.inf).min(axis=1)


def simulate(model: LidarModel, mount: Mount, boxes, stamp: float = 0.0, odom=None, rng=None,
             noise: float | None = None, floor: bool = True, mixed: float = 0.3, surface=None) -> LidarFrame:
    """Một vòng quét của lidar ảo trong cảnh gồm các hộp ``boxes`` (tọa độ cố định) và mặt sàn z = 0.

    ``odom`` (``OdomBuffer``): robot chạy trong lúc quét nên đám mây bị méo như thật; bỏ trống: đứng yên ở gốc.
    ``mixed``: ở mép vật, chùm tia trúng cả vật lẫn nền phía sau; tỷ lệ tia cho cự ly lơ lửng ở giữa.
    ``surface``: (các điểm, khoảng cách giữa chúng) của vật không ghép từ khối hộp.
    """
    rng = np.random.default_rng() if rng is None else rng
    D, times = _beams(model, rng)
    T, t = mount.T_base_link(), np.full(len(D), np.inf)
    groups = [slice(None)]
    if odom is not None:                                    # mỗi 2 ms robot coi như đứng yên
        slot = np.floor((times + model.period) / 0.002).astype(int)
        groups = [np.flatnonzero(slot == k) for k in np.unique(slot)]
    for g in groups:
        T_world = T
        if odom is not None:
            x, y, yaw = odom.at(stamp + float(times[g].mean()))
            T_world = T_from_xyz_yaw(x, y, 0.0, yaw) @ T
        rays = D[g] @ T_world[:3, :3].T
        t[g] = raycast_boxes(T_world[:3, 3], rays, boxes, floor_z=0.0 if floor else None)[0]
        if surface is not None:
            t[g] = np.fmin(t[g], _to_surface(T_world[:3, 3], rays, *surface))
    sigma = model.noise if noise is None else noise
    if sigma > 0.0:
        if model.fov is None:                               # tia kế bên trong cùng một vòng
            after = np.roll(t, -1)
            with np.errstate(invalid="ignore"):
                jump = after - t
            edge = np.isfinite(jump) & (np.abs(jump) > 0.05) & (rng.random(len(t)) < mixed)
            t = np.where(edge, t + rng.random(len(t)) * np.where(edge, jump, 0.0), t)
        t = t + rng.normal(0.0, sigma, len(t))
    ok = np.isfinite(t) & (t >= model.min_range) & (t <= model.max_range)
    return LidarFrame(D[ok] * t[ok, None], stamp, times[ok], model.planar)
