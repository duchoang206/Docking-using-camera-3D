"""Template của vật cần dock: tập điểm + pháp tuyến trong FRAME VẬT.

Frame vật: gốc tại tâm mặt trước, trên sàn (z=0); +x hướng vào trong vật; +z lên.
Chỉ giữ phần bề mặt NHÌN THẤY ĐƯỢC từ phía robot tiến tới (phía x < 0).

3 cách tạo:
- template_from_boxes : ray-cast từ nhiều điểm nhìn ảo (pallet, rack, dock chữ V...)
- template_from_mesh  : lấy mẫu bề mặt CAD (STL/OBJ), bỏ mặt quay lưng
- template_from_points: từ đám mây quét thực tế đã đưa về frame vật
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import fileio
from .cloud import estimate_normals, voxel_downsample
from .shapes import raycast_boxes


def resolve_template(path: str) -> str:
    """Đường dẫn tới file .npz, hoặc tên một template có sẵn trong thư mục ``templates`` của gói."""
    roots = [Path(), Path(__file__).resolve().parents[2] / "templates"]     # chạy thẳng từ mã nguồn
    try:
        from ament_index_python.packages import get_package_share_directory

        roots.append(Path(get_package_share_directory("camera3d_docking")) / "templates")
    except Exception:  # noqa: BLE001 - không có ROS hoặc gói chưa cài
        pass
    for root in roots:
        if (root / path).is_file():
            return str(root / path)
    raise FileNotFoundError(f"Không tìm thấy template: {path}")


@dataclass
class Template:
    points: np.ndarray
    normals: np.ndarray
    name: str = ""
    meta: dict = field(default_factory=dict)

    def __post_init__(self):
        self.points = np.ascontiguousarray(self.points, dtype=np.float64).reshape(-1, 3)
        N = np.asarray(self.normals, dtype=np.float64).reshape(-1, 3)
        norm = np.linalg.norm(N, axis=1, keepdims=True)
        self.normals = np.ascontiguousarray(N / np.where(norm > 0, norm, 1.0))
        if len(self.points) != len(self.normals):
            raise ValueError("points và normals phải cùng số phần tử")

    @property
    def bounds(self):
        """(góc nhỏ nhất, góc lớn nhất) của hộp bao, tính một lần rồi dùng lại."""
        if getattr(self, "_bounds", None) is None:
            self._bounds = self.points.min(axis=0), self.points.max(axis=0)
        return self._bounds

    def kdtree(self):
        """KD-tree (scipy cKDTree) trên các điểm template, tạo một lần rồi dùng lại."""
        if getattr(self, "_kdtree", None) is None:
            from scipy.spatial import cKDTree

            self._kdtree = cKDTree(self.points)
        return self._kdtree

    def nearest_grid(self, resolution: float, margin: float):
        """Lưới tra điểm gần nhất, dựng một lần rồi dùng lại: vật to mất tới 3 s, trong lúc đó không đo được."""
        cache = self.__dict__.setdefault("_grid_cache", {})
        key = round(float(resolution), 6), round(float(margin), 6)
        if key not in cache:
            from .registration import NearestTemplateGrid

            cache[key] = NearestTemplateGrid(self.points, resolution, margin=margin)
        return cache[key]

    def facing_mask(self, cam_pos_obj, min_cos: float = 0.0) -> np.ndarray:
        """Điểm có pháp tuyến quay về phía camera (frame vật) với cos(góc tới) > min_cos.

        min_cos > 0 loại các mặt nhìn gần song song (camera lấy mẫu rất thưa ở đó).
        """
        v = np.asarray(cam_pos_obj, dtype=float) - self.points
        dist = np.linalg.norm(v, axis=1)
        return (v * self.normals).sum(axis=1) > min_cos * dist

    def front_points(self, z_min: float = -1e9, thickness: float = 0.03, max_points: int = 400):
        """Điểm của mặt trước vật (phần gần robot nhất) cao hơn ``z_min``. Cache theo ``z_min``."""
        cache = self.__dict__.setdefault("_front_cache", {})
        key = round(float(z_min), 4)
        if key not in cache:
            x = self.points[:, 0]
            F = self.points[(x < np.percentile(x, 1) + thickness) & (self.points[:, 2] > z_min)]
            cache[key] = F[:: max(1, len(F) // max_points)]
        return cache[key]

    def front_rows(self, z_min: float = -1e9, height: float = 0.02, thickness: float = 0.03):
        """Mép của mặt trước theo từng hàng cao ``height``: (x mặt trước, mảng (K, 3) gồm z, y_min, y_max).

        Mẫu của lidar 2D chỉ có một hàng: mỗi chân, mỗi khối gỗ là một đoạn riêng, xếp từ phải sang trái.
        """
        cache = self.__dict__.setdefault("_row_cache", {})
        key = round(float(z_min), 4)
        if key not in cache:
            x0 = float(np.percentile(self.points[:, 0], 1))
            F = self.points[(self.points[:, 0] < x0 + thickness) & (self.points[:, 2] > z_min)]
            rows = []
            for k in np.unique(np.floor(F[:, 2] / height).astype(int)):
                y = np.sort(F[np.floor(F[:, 2] / height).astype(int) == k, 1])
                cut = np.flatnonzero(np.diff(y) > 0.04) + 1 if self.planar else []
                rows += [(k * height, s[0], s[-1]) for s in np.split(y, cut) if len(s) >= 4]
            cache[key] = (x0, np.array(rows).reshape(-1, 3))
        return cache[key]

    @property
    def planar(self) -> bool:
        """Mẫu là một lát cắt ngang (lidar 2D)."""
        lo, hi = self.bounds
        return bool(hi[2] - lo[2] < 1e-6)

    def seen_from(self, cam_obj, min_cos: float) -> "Template":
        """Phần mẫu nhìn thấy được từ ``cam_obj`` (frame vật), không kể các mặt nhìn quá xiên."""
        seen = self.facing_mask(cam_obj, min_cos)
        if seen.sum() <= 10:
            return self
        return Template(self.points[seen], self.normals[seen], name=self.name, meta=self.meta)

    def is_flat(self, z_min: float = -1e9) -> bool:
        """Mặt trước không có hốc (thùng, tủ): nhìn thẳng vào thì chỉ hai mép cho biết lệch ngang."""
        return not len(self.free_samples(z_min)[0])

    def free_samples(self, z_min: float = -1e9, clearance: float = 0.04,
                     depths=(0.0, 0.02, 0.04, 0.06, 0.08), spacing: float = 0.02, max_columns: int = 400):
        """Điểm mẫu ở chỗ PHẢI TRỐNG ngay sau mặt trước vật (hốc càng pallet, lòng chữ V).

        Trả (S, hole): S (K, D, 3) gồm K cột (y, z), mỗi cột lấy D độ sâu x; hole (K,) là số thứ
        tự hốc của từng cột (pallet có 2 hốc). Mẫu cách mọi điểm template >= ``clearance``, nên
        nhiễu depth và sai số pose cỡ 1-2 cm không bị tính nhầm là "có vật chắn".
        Vật không có hốc (tấm phẳng, thùng) -> K = 0. Kết quả được cache.
        """
        from scipy.ndimage import label

        cache = self.__dict__.setdefault("_free_cache", {})
        key = (round(float(z_min), 4), clearance)
        if key not in cache:
            lo, hi = self.bounds
            ys = np.arange(lo[1] + clearance, hi[1] - clearance + 1e-9, spacing)
            zs = np.arange(max(lo[2], z_min) + 0.01, hi[2] - 0.01 + 1e-9, spacing / 2)
            if self.planar:
                zs = hi[2:]                                         # lát cắt của lidar 2D: chỉ có một độ cao
            X = lo[0] + np.asarray(depths, dtype=float)
            Y, Z, XX = np.meshgrid(ys, zs, X, indexing="ij")
            S = np.stack([XX, Y, Z], axis=-1)                       # (ny, nz, D, 3)
            if S.size:
                far = self.kdtree().query(S.reshape(-1, 3))[0].reshape(S.shape[:3]) >= clearance
                hole, _ = label(far.all(axis=2))
                S, hole = S[hole > 0], hole[hole > 0]
            else:
                S, hole = np.zeros((0, len(X), 3)), np.zeros(0, dtype=int)
            if len(S) > max_columns:
                pick = np.linspace(0, len(S) - 1, max_columns).astype(int)
                S, hole = S[pick], hole[pick]
            cache[key] = (S, hole)
        return cache[key]

    def solid_samples(self, z_min: float = -1e9, margin: float = 0.015, tile: float = 0.10, spacing: float = 0.01,
                      max_points: int = 600):
        """Điểm nằm hẳn BÊN TRONG mặt trước vật (cách mép ít nhất ``margin``): tia lidar tới đó bắt buộc phải dừng.

        Trả (S, ô): S (K, 3), và số thứ tự ô vuông cạnh ``tile`` chứa từng điểm (một chân xe, một khối gỗ là 1-2 ô).
        Chỉ lấy mặt quay thẳng về robot: tia đi sát vách xiên của trạm sạc còn đi thêm một đoạn dài mới chạm vách.
        """
        cache = self.__dict__.setdefault("_solid_cache", {})
        key = round(float(z_min), 4)
        if key not in cache:
            x = self.points[:, 0]
            S, cell = _solid_part(self.points[(x < np.percentile(x, 1) + 0.03) & (self.normals[:, 0] < -0.7)],
                                  z_min, margin, tile, spacing)
            S, cell = S[:: len(S) // max_points + 1], cell[:: len(S) // max_points + 1]
            cache[key] = (S, np.unique(cell, axis=0, return_inverse=True)[1].ravel())
        return cache[key]

    def rows(self, z_min: float = -1e9, max_points: int = 600, least: float = 0.15):
        """Mọi HÀNG mặt quay thẳng về robot: hai chân trước, hai chân sau; hàng khối gỗ đầu, giữa, cuối.

        Trả (S, D, U, V). S (K, 3): điểm nằm hẳn bên trong các mặt đó. D (M, 3): dời đi bao nhiêu thì mặt trước trùng
        vào một phần khác của chính vật (xe đẩy: chân trước vào chân sau, chân trái vào chân phải; thùng: không có).
        U, V (M, K) bool: dời xuôi, dời ngược như vậy thì điểm nào của S không trùng vào đâu cả.
        """
        from scipy.ndimage import maximum_filter1d
        from scipy.spatial import cKDTree

        cache = self.__dict__.setdefault("_rows_cache", {})
        key = round(float(z_min), 4)
        if key not in cache:
            F = self.points[(self.normals[:, 0] < -0.9) & (self.points[:, 2] >= z_min)]
            F = F[np.argsort(F[:, 0], kind="stable")]
            parts = [(R, _solid_part(R, z_min, step=0.0025 if self.planar else 0.01)[0])
                     for R in np.split(F, np.flatnonzero(np.diff(F[:, 0]) > 0.02) + 1)]
            parts = [(R, S) for R, S in parts if len(S)]
            S, D = np.vstack([np.zeros((0, 3))] + [S for _, S in parts]), []
            S = S[:: len(S) // max_points + 1]
            for R, _ in parts:
                (y, lo), hi = F.min(axis=0)[1:], F.max(axis=0)[1:]
                Y, Z = np.meshgrid(np.arange(y - 0.02, hi[0] + 0.025, 0.01), np.arange(lo, hi[1] + 1e-6, 0.01))
                solid = cKDTree(R[:, 1:]).query(np.stack([Y, Z], axis=-1))[0] <= 0.009      # (cao, ngang) có mặt vật
                rise, fall = solid[:, 1:] & ~solid[:, :-1], solid[:, :-1] & ~solid[:, 1:]
                if not D:
                    first = solid, rise, fall
                    D = [np.zeros((0, 3))]
                # Dời hàng đầu sang ngang từng cm: bao nhiêu phần mặt, bao nhiêu mép trái và phải trùng vào hàng này.
                area, up, down = (sum(np.correlate(maximum_filter1d(q.astype(float), w), p.astype(float), "full")
                                      for p, q in zip(P, Q))
                                  for P, Q, w in zip(first, (solid, rise, fall), (1, 3, 3)))
                edges = np.r_[0.0, (up + down) / (first[1].sum() + first[2].sum()), 0.0]
                top = np.flatnonzero((edges >= maximum_filter1d(edges, 7) - 1e-9) & (edges > 0.2)
                                     & (area / first[0].sum() > least))
                dy = 0.01 * (np.array([k.mean() for k in np.split(top, np.flatnonzero(np.diff(top) > 1) + 1) if len(k)])
                             - (Y.shape[1] - 1))
                dx = float(np.median(R[:, 0]) - np.median(parts[0][0][:, 0]))
                D.append(np.c_[np.full(len(dy), dx), dy, np.zeros(len(dy))][(dx > 0.0) | (np.abs(dy) > 0.15)])
            D, flat = np.vstack(D or [np.zeros((0, 3))]), (1 / 3, 1.0, 1.0)      # hai hàng cách nhau dưới 6 cm là một
            U, V = (np.array([~np.isfinite(cKDTree(F * flat).query((S + k * d) * flat, distance_upper_bound=0.02)[0])
                              for d in D], dtype=bool).reshape(len(D), len(S)) for k in (1, -1))
            cache[key] = S, D, U, V
        return cache[key]

    def save(self, path) -> None:
        path = Path(path)
        if path.suffix.lower() == ".pcd":
            fileio.write_pcd(path, self.points, self.normals, binary=True)
            return
        np.savez_compressed(path, points=self.points, normals=self.normals,
                            name=np.array(self.name), meta=np.array(json.dumps(self.meta)))

    @classmethod
    def load(cls, path) -> "Template":
        path = Path(path)
        if path.suffix.lower() == ".pcd":
            d = fileio.read_pcd(path)
            P = np.c_[d["x"], d["y"], d["z"]].astype(np.float64)
            if "normal_x" in d:
                N = np.c_[d["normal_x"], d["normal_y"], d["normal_z"]]
            else:
                N = estimate_normals(P, k=12, viewpoint=(-2.0, 0.0, 0.5))
            return cls(P, N, name=path.stem, meta={"source": "pcd", "file": path.name})
        with np.load(path, allow_pickle=False) as data:
            return cls(data["points"], data["normals"], name=str(data["name"]),
                       meta=json.loads(str(data["meta"])))


def _solid_part(F, z_min: float, margin: float = 0.015, tile: float = 0.10, spacing: float = 0.01, step: float = 0.01):
    """Lưới điểm (cách nhau ``step``) nằm trong mảng mặt phẳng ``F`` quay về robot, cách mép ít nhất ``margin``.

    Trả (điểm, số thứ tự ô vuông cạnh ``tile`` theo ngang và đứng). ``spacing``: khoảng cách giữa các điểm của ``F``.
    """
    from scipy.ndimage import distance_transform_edt
    from scipy.spatial import cKDTree

    planar = len(F) > 2 and np.ptp(F[:, 2]) < 1e-6                              # lát cắt của lidar 2D
    if len(F) < 10 and not planar:
        return np.zeros((0, 3)), np.zeros((0, 2), dtype=int)
    lo, hi, reach = F.min(axis=0)[1:], F.max(axis=0)[1:], 0.9 * spacing
    g = [np.arange(a - 2 * spacing, b + 2.5 * spacing, step) for a, b in zip(lo, hi)]
    G = np.stack(np.meshgrid(g[0], lo[1:] if planar else g[1], indexing="ij"), axis=-1)
    d, near = cKDTree(F[:, 1:]).query(G)
    inside = distance_transform_edt(d <= reach) * step - reach                  # cách mép mặt đó bao xa
    k = (inside >= margin) & (G[..., 1] >= z_min)
    return np.c_[F[near[k], 0], G[k]], np.floor((G[k] - np.maximum(lo, [lo[0], z_min])) / tile).astype(int)


def _merge(points, normals, spacing):
    """Voxel hóa điểm; pháp tuyến lấy từ điểm gốc gần nhất (giữ pháp tuyến chính xác)."""
    from scipy.spatial import cKDTree

    P = np.vstack(points)
    N = np.vstack(normals)
    Q, _ = voxel_downsample(P, spacing)
    _, idx = cKDTree(P).query(Q)
    return Q, N[idx]


def _look_at(pos, target):
    """R_obj_optical cho camera tại pos nhìn về target (trục z quang học hướng tới target)."""
    z = np.asarray(target, float) - np.asarray(pos, float)
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def template_from_boxes(boxes, name: str, spacing: float = 0.01, cam_heights=(0.25, 0.6),
                        distances=(1.2, 2.0), angles_deg=(-40, -20, 0, 20, 40),
                        meta: dict | None = None) -> Template:
    """Ray-cast mô hình hộp từ nhiều điểm nhìn phía trước, chỉ giữ điểm nhìn thấy được."""
    lo = np.min([np.asarray(b.center) - np.asarray(b.size) / 2 for b in boxes], axis=0)
    hi = np.max([np.asarray(b.center) + np.asarray(b.size) / 2 for b in boxes], axis=0)
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                        for z in (lo[2], hi[2])])
    target = np.array([(lo[0] + hi[0]) / 2, 0.0, (lo[2] + hi[2]) / 2])
    pts, nrm = [], []
    for h in cam_heights:
        for r in distances:
            for a in np.radians(angles_deg):
                pos = np.array([-r * math.cos(a), r * math.sin(a), h])
                R = _look_at(pos, target)
                c_opt = (corners - pos) @ R          # góc hộp bao trong frame quang học
                c_opt = c_opt[c_opt[:, 2] > 1e-3]
                if len(c_opt) == 0:
                    continue
                u = c_opt[:, 0] / c_opt[:, 2]
                v = c_opt[:, 1] / c_opt[:, 2]
                step = spacing / (2.0 * np.linalg.norm(target - pos))
                uu, vv = np.meshgrid(np.arange(u.min(), u.max() + step, step),
                                     np.arange(v.min(), v.max() + step, step))
                d_opt = np.stack([uu.ravel(), vv.ravel(), np.ones(uu.size)], axis=1)
                d = d_opt @ R.T
                d /= np.linalg.norm(d, axis=1, keepdims=True)
                t, n = raycast_boxes(pos, d, boxes, floor_z=None)
                hit = np.isfinite(t)
                pts.append(pos + d[hit] * t[hit, None])
                nrm.append(n[hit])
    if not pts or sum(len(p) for p in pts) == 0:
        raise ValueError("Không có điểm nào nhìn thấy được — kiểm tra mô hình hộp")
    P, N = _merge(pts, nrm, spacing)
    info = {"source": "boxes", "spacing": spacing, "n_boxes": len(boxes)}
    info.update(meta or {})
    return Template(P, N, name=name, meta=info)


def template_from_points(points_obj, viewpoint_obj, voxel: float = 0.01, k_normals: int = 12,
                         name: str = "", meta: dict | None = None) -> Template:
    """Template từ đám mây thực tế đã ở frame vật; pháp tuyến quay về viewpoint."""
    P, _ = voxel_downsample(np.asarray(points_obj, dtype=np.float64), voxel)
    N = estimate_normals(P, k=k_normals, viewpoint=viewpoint_obj)
    info = {"source": "points", "voxel": voxel}
    info.update(meta or {})
    return Template(P, N, name=name, meta=info)


def template_from_mesh(V, F, spacing: float = 0.01, approach_dir=(1.0, 0.0, 0.0), name: str = "",
                       meta: dict | None = None, seed: int = 0) -> Template:
    """Lấy mẫu bề mặt mesh theo diện tích; bỏ mặt quay lưng và mặt đáy (không nhìn thấy).

    Hạn chế: không xét che khuất (đủ dùng cho vật lồi; vật lõm nên quét thực tế).
    """
    V = np.asarray(V, dtype=np.float64)
    F = np.asarray(F, dtype=np.int64)
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    cr = np.cross(b - a, c - a)
    area2 = np.linalg.norm(cr, axis=1)
    ok = area2 > 1e-12
    n = np.zeros_like(cr)
    n[ok] = cr[ok] / area2[ok, None]
    keep = ok & (n @ np.asarray(approach_dir, float) <= 1e-6) & (n[:, 2] >= -0.5)
    if not keep.any():
        raise ValueError("Không còn mặt nào nhìn thấy được từ hướng tiếp cận")
    a, b, c, n, area = a[keep], b[keep], c[keep], n[keep], area2[keep] / 2.0
    counts = np.maximum(1, np.ceil(4.0 * area / spacing**2)).astype(int)
    rng = np.random.default_rng(seed)
    tri = np.repeat(np.arange(len(area)), counts)
    r1 = np.sqrt(rng.random(len(tri)))
    r2 = rng.random(len(tri))
    P = (1 - r1)[:, None] * a[tri] + (r1 * (1 - r2))[:, None] * b[tri] + (r1 * r2)[:, None] * c[tri]
    Q, N = _merge([P], [n[tri]], spacing)
    info = {"source": "mesh", "spacing": spacing}
    info.update(meta or {})
    return Template(Q, N, name=name, meta=info)
