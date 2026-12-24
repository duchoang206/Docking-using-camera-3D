"""Hiệu chuẩn ngoại tham số: camera nằm ở đâu, quay hướng nào trên robot (thuần numpy).

6 ẩn số chia làm hai phần độc lập:
- roll, pitch, độ cao z : từ MẶT SÀN camera nhìn thấy, không cần đo gì.
- x, y, yaw             : từ một vật đã biết vị trí so với base_link (pallet đo bằng thước).
Yaw quan trọng nhất và ``floor_leveling`` KHÔNG sửa được: lệch 1° là lệch ngang 2.6 cm ở cự ly 1.5 m.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

import numpy as np

from .cloud import finite_points, fit_plane_ransac
from .geometry import (R_LINK_FROM_OPTICAL, T_from_xyz_rpy, T_from_xyz_yaw, inv_T, make_T, pose2d, rpy_from_R,
                       transform_points)


@dataclass
class Mount:
    """Pose của camera (trục x tới trước, y trái, z lên) trong base_link. Đơn vị m, độ.

    pitch dương = chúc xuống; yaw 180 = camera nhìn ra sau (xe lùi vào lấy hàng).
    """
    x: float = 0.25
    y: float = 0.0
    z: float = 0.30
    roll_deg: float = 0.0
    pitch_deg: float = 10.0
    yaw_deg: float = 0.0

    @classmethod
    def from_T(cls, T) -> "Mount":
        """Từ ma trận 4x4 (vd TF của ROS), ngược với ``T_base_link``."""
        return cls(*(float(v) for v in T[:3, 3]), *(math.degrees(a) for a in rpy_from_R(T[:3, :3])))

    def T_base_link(self) -> np.ndarray:
        r, p, w = np.radians([self.roll_deg, self.pitch_deg, self.yaw_deg])
        return T_from_xyz_rpy(self.x, self.y, self.z, r, p, w)

    def T_base_optical(self) -> np.ndarray:
        return self.T_base_link() @ make_T(R_LINK_FROM_OPTICAL, (0.0, 0.0, 0.0))

    def save(self, path) -> None:
        with open(path, "w", encoding="utf-8") as f:
            json.dump({k: round(v, 5) for k, v in asdict(self).items()}, f, indent=2)

    @classmethod
    def load(cls, path) -> "Mount":
        with open(path, encoding="utf-8") as f:
            return cls(**{k: float(v) for k, v in json.load(f).items()})

    def ros_command(self, child: str = "camera_link") -> str:
        r, p, w = np.radians([self.roll_deg, self.pitch_deg, self.yaw_deg])
        return ("ros2 run tf2_ros static_transform_publisher "
                f"--x {self.x:.4f} --y {self.y:.4f} --z {self.z:.4f} "
                f"--roll {r:.5f} --pitch {p:.5f} --yaw {w:.5f} "
                f"--frame-id base_link --child-frame-id {child}")


def pose_from_corners(left, right):
    """(x, y, yaw) của vật từ hai góc trước chạm sàn, đo trong base_link.

    ``left``/``right`` là trái/phải khi ĐỨNG Ở ROBOT nhìn vào vật. Đo hai góc cách nhau 0.8 m, mỗi góc
    sai 2 mm thì yaw chỉ sai ~0.2° — chính xác hơn nhiều so với đo góc trực tiếp.
    """
    (lx, ly), (rx, ry) = left, right
    return (lx + rx) / 2, (ly + ry) / 2, math.atan2(ly - ry, lx - rx) - math.pi / 2


def find_floor(points_link, rng=None, max_roll_deg: float = 15.0, pitch_deg=(-10.0, 60.0),
               height=(0.05, 2.5)):
    """(roll, pitch, độ cao camera) từ mặt sàn, điểm trong trục camera (x tới, y trái, z lên).

    Mặt phẳng lớn nhất có thể là tường hoặc hông thùng hàng -> loại theo góc nghiêng rồi tìm tiếp.
    Trả None nếu không thấy sàn.
    """
    rng = np.random.default_rng(0) if rng is None else rng
    P = finite_points(points_link).astype(np.float64)
    if len(P) > 30000:
        P = P[rng.choice(len(P), 30000, replace=False)]
    for _ in range(6):
        fit = fit_plane_ransac(P, threshold=0.01, iterations=200, rng=rng) if len(P) > 500 else None
        if fit is None or fit.inliers.sum() < 500:
            return None
        n = fit.normal
        pitch, roll = -math.asin(max(-1.0, min(1.0, n[0]))), math.atan2(n[1], n[2])
        if (abs(math.degrees(roll)) <= max_roll_deg and height[0] <= fit.d <= height[1]
                and pitch_deg[0] <= math.degrees(pitch) <= pitch_deg[1]
                and float((P @ n + fit.d < -0.03).mean()) < 0.03):     # sàn: gần như không gì ở dưới
            return roll, pitch, float(fit.d)
        P = P[~fit.inliers]
    return None


def calibrate(clouds_optical, estimator, object_pose):
    """Tính ``Mount`` từ các cloud (frame quang học) nhìn vật ở ``object_pose`` = (x, y, yaw) đã đo.

    Trả (Mount, độ lệch chuẩn từng tham số, danh sách lý do các khung bị bỏ).
    """
    rows, skipped = [], []
    for cloud in clouds_optical:
        P = finite_points(np.asarray(cloud).reshape(-1, 3)) @ R_LINK_FROM_OPTICAL.T
        floor = find_floor(P)
        if floor is None:
            skipped.append("không thấy mặt sàn")
            continue
        roll, pitch, h = floor
        # Frame tạm: ngay dưới camera, trên sàn, cùng hướng nhìn. Chỉ còn thiếu x, y, yaw so với base.
        T_tmp_cam = T_from_xyz_rpy(0.0, 0.0, h, roll, pitch, 0.0)
        estimator.reset()
        det = estimator.process(transform_points(T_tmp_cam, P), T_tmp_cam[:3, 3])
        if det.status.value != "OK":
            skipped.append(f"{det.status.value}: {det.message}")
            continue
        rows.append(seat(object_pose, det.T_base_obj, floor))
    return average(rows, skipped)


def seat(object_pose, T_tmp_obj, floor) -> tuple:
    """(x, y, z, roll, pitch, yaw) của cảm biến trong base_link: vật thật ở ``object_pose``, còn cảm biến thấy nó ở
    ``T_tmp_obj`` trong hệ nằm trên sàn, ngay dưới cảm biến."""
    seen = pose2d(T_tmp_obj)
    x, y, yaw = pose2d(T_from_xyz_yaw(object_pose[0], object_pose[1], 0.0, object_pose[2])
                       @ inv_T(T_from_xyz_yaw(seen[0], seen[1], 0.0, seen[2])))
    return x, y, floor[2], math.degrees(floor[0]), math.degrees(floor[1]), yaw


def average(rows, skipped):
    """Trung bình các lần đo của ``seat``: (Mount, độ lệch chuẩn từng tham số, ``skipped``)."""
    if not rows:
        return None, None, skipped
    A = np.array(rows)
    mean_yaw = math.atan2(np.sin(A[:, 5]).mean(), np.cos(A[:, 5]).mean())   # đúng cả quanh ±180°
    spread = np.degrees((A[:, 5] - mean_yaw + math.pi) % (2 * math.pi) - math.pi)
    A[:, 5] = math.degrees(mean_yaw) + spread
    return Mount(*(float(v) for v in A.mean(axis=0))), A.std(axis=0), skipped
