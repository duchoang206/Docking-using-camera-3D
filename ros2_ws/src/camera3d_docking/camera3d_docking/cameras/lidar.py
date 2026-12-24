"""Nguồn vòng quét lidar không cần phần cứng: lidar ảo, và file điểm đã ghi (NPZ, PCD, CSV).

Dùng y như camera, chỉ khác mỗi lần đọc ra một ``LidarFrame``. Lidar thật: chạy driver ROS 2 của hãng rồi trỏ
node ``pose_estimator`` vào topic của nó, hoặc gửi từng vòng quét vào ứng dụng (tools/lidar_bridge.py).
"""
from __future__ import annotations

import glob
import math
from pathlib import Path

import numpy as np

from ..core.calibration import Mount
from ..core.fileio import read_pcd
from ..core.geometry import T_from_xyz_yaw, transform_points
from ..core.lidar import MODELS, TIME_FIELDS, LidarFrame, LidarModel, point_times, simulate
from ..core.shapes import Box, euro_pallet_boxes, place_boxes
from ..core.synthetic import warehouse_clutter
from .base import CameraError, DepthCamera

# Chỗ gắn hợp lý của từng loại: Livox chỉ nhìn xuống được 7° nên phải chúc 20°; lidar 2D phải thấp hơn 10 cm mới
# quét trúng khối gỗ của pallet.
MOUNTS = {"3d-16": Mount(0.25, 0.0, 0.30, 0.0, 0.0, 0.0), "3d-32": Mount(0.25, 0.0, 0.30, 0.0, 0.0, 0.0),
          "livox": Mount(0.25, 0.0, 0.30, 0.0, 20.0, 0.0), "2d": Mount(0.25, 0.0, 0.06, 0.0, 0.0, 0.0)}
ROOM = [Box((6.1, 0.0, 1.5), (0.2, 8.4, 3.0)), Box((-3.1, 0.0, 1.5), (0.2, 8.4, 3.0)),
        Box((1.5, 4.1, 1.5), (9.4, 0.2, 3.0)), Box((1.5, -4.1, 1.5), (9.4, 0.2, 3.0))]


class SyntheticLidar(DepthCamera):
    """Lidar ảo trên robot, nhìn một vật đứng yên trong căn phòng 9 x 8 m.

    ``path`` (``OdomBuffer``): robot thật sự đang chạy ra sao, khi đó vòng quét bị méo như thật.
    """

    def __init__(self, kind: str = "3d-16", distance: float = 1.8, lateral: float = 0.10, yaw_deg: float = 8.0,
                 scene: str = "clean", frames: int = 0, boxes=None, mount: Mount | None = None, seed: int = 0):
        self.model, self.mount = MODELS[kind], mount or MOUNTS[kind]
        self.object_pose = (distance, lateral, math.radians(yaw_deg))
        self.boxes = euro_pallet_boxes() if boxes is None else boxes
        self.extra = warehouse_clutter(scene, *self.object_pose) + ROOM
        self.path, self.frames, self.k = None, frames, 0
        self.beams, self.dots, self.gap = self.model, None, 0.0       # tia quét ra; bề mặt của vật không có khối hộp
        self.rng = np.random.default_rng(seed)
        self.name = f"lidar ảo {kind}, cảnh {scene!r}, vật thật tại x={distance} y={lateral} yaw={yaw_deg}°"

    def read(self, timeout: float = 2.0, stamp: float | None = None) -> LidarFrame | None:
        if self.frames and self.k >= self.frames:
            return None
        k, self.k = self.k, self.k + 1
        x, y, yaw = self.object_pose
        surface = None if self.dots is None else (transform_points(T_from_xyz_yaw(x, y, 0.0, yaw), self.dots), self.gap)
        frame = simulate(self.beams, self.mount, place_boxes(self.boxes, x, y, yaw) + self.extra,
                         k * self.model.period if stamp is None else stamp, self.path, self.rng, surface=surface)
        frame.seq = k
        return frame


def save_scans(path, frames) -> None:
    """Ghi các vòng quét ra .npz, mở lại được bằng ``LidarFile``."""
    frames = list(frames)
    timed = all(f.times is not None for f in frames)
    np.savez_compressed(path, points=np.vstack([f.points for f in frames]).astype(np.float32),
                        starts=np.cumsum([0] + [len(f.points) for f in frames]),
                        stamps=np.array([f.stamp for f in frames]), planar=frames[0].planar,
                        times=np.concatenate([f.times for f in frames]).astype(np.float32) if timed else np.zeros(0))


class LidarFile(DepthCamera):
    """Phát lại vòng quét từ file.

    - ``.npz`` của ``save_scans``; ``.pcd``, mỗi file một vòng: nhiều file thì ghi dấu * hoặc đưa cả thư mục.
    - ``.csv``, ``.txt``, ``.xyz``: cột x, y, z (theo tên cột nếu có), như LidarView và Livox Viewer xuất ra. Lidar 2D:
      cột góc (độ, tăng ngược chiều kim đồng hồ) và cự ly. Đơn vị m hoặc mm đều được.
    """

    def __init__(self, file, model: LidarModel):
        self.model, self.k = model, 0
        path = Path(file)
        if path.is_dir():
            files = sorted(p for p in path.iterdir() if p.suffix.lower() in _READERS)
        else:
            files = [Path(p) for p in sorted(glob.glob(str(path)))] or [path]
        self.scans, known = [], ", ".join(_READERS).upper()
        for p in files:
            read = _READERS.get(p.suffix.lower())
            if read is None:
                raise CameraError(f"Không đọc được {p.name!r}: chỉ nhận {known.replace('.', '')}. File .bag của ROS thì "
                                  "phát lại bằng ros2 bag play")
            try:
                self.scans += read(p, model)
            except Exception as ex:  # noqa: BLE001 - thiếu file, sai định dạng, thiếu cột... đều báo như nhau
                raise CameraError(f"Không đọc được file quét {p.name!r}: {ex}") from ex
        if not self.scans:
            raise CameraError(f"Không có file quét nào ({known}) trong {str(file)!r}")
        self.name = f"phát lại {path.name} ({len(self.scans)} vòng quét)"

    def read(self, timeout: float = 2.0) -> LidarFrame | None:
        if self.k >= len(self.scans):
            return None
        P, times, stamp, planar = self.scans[self.k]
        self.k += 1
        return LidarFrame(P, (self.k - 1) * self.model.period if stamp is None else stamp, times, planar, self.k - 1)


# Mỗi hàm đọc trả danh sách (điểm (N, 3) m, thời điểm từng điểm hoặc None, giờ của vòng hoặc None, lidar 2D không).
def _read_npz(path, model):
    with np.load(path, allow_pickle=False) as d:
        P, times, cut, stamps = d["points"].astype(float), d["times"], d["starts"], d["stamps"]
        return [(P[a:b], times[a:b] if len(times) else None, float(t), bool(d["planar"]))
                for a, b, t in zip(cut[:-1], cut[1:], stamps)]


def _read_pcd(path, model):
    d = read_pcd(path)
    P = np.c_[d["x"], d["y"], d["z"]].astype(float)
    times = next((point_times(d[k]) for k in TIME_FIELDS if k in d), None)
    ok = np.isfinite(P).all(axis=1)
    return [(_metres(P[ok]), None if times is None else times[ok], None, model.planar)]


def _read_text(path, model):
    lines = [line for line in path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
             if line.strip() and not line.lstrip().startswith("#")]
    sep = next((c for c in ";,\t" if c in lines[0]), None)
    names = [w.strip().strip('"').lower() for w in lines[0].split(sep)]
    try:
        header = not [float(w) for w in names]
    except ValueError:
        header = True
    xyz = [next((i for i, n in enumerate(names) if n == k or n.endswith(f"_xyz:{j}")), None) for j, k in enumerate("xyz")]
    polar = model.planar and None in xyz[:2]
    cols = (0, 1) if polar else (0, 1, 2) if None in xyz else xyz
    T = np.loadtxt(lines[header:], delimiter=sep, usecols=cols, ndmin=2)
    if polar:
        T = T[T[:, 1] > 0.0]
        a, r = np.radians(T[:, 0]), _metres(T[:, 1:])[:, 0]
        T = np.c_[r * np.cos(a), r * np.sin(a), np.zeros(len(r))]
    return [(T[np.isfinite(T).all(axis=1)] if polar else _metres(T[np.isfinite(T).all(axis=1)]), None, None, model.planar)]


def _metres(P):
    """Không lidar nào đo tới 100 m trong nhà: số lớn cỡ đó là mm."""
    return P / 1000.0 if len(P) and np.median(np.linalg.norm(P, axis=1)) > 100.0 else P


_READERS = {".npz": _read_npz, ".pcd": _read_pcd, ".csv": _read_text, ".txt": _read_text, ".xyz": _read_text}
