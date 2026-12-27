"""Quét vật đứng trước camera thành mẫu nhận dạng, không cần đo kích thước.

    nhiều khung -> trung vị (giảm nhiễu) -> bỏ sàn -> cụm điểm liền nhau ở giữa hình
    -> mặt trước = mặt đứng lớn nhất quay về camera -> mẫu -> đo thử lại chính khung vừa quét

Góc 0° của vật quét là lúc camera nhìn thẳng vuông góc với mặt trước đó.
"""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from ..core import template as tp
from ..core.calibration import find_floor
from ..core.cloud import estimate_normals, finite_points, voxel_downsample
from ..core.depth import DepthFrame
from ..core.estimator import DockPoseEstimator, EstimatorParams, Status
from ..core.geometry import R_LINK_FROM_OPTICAL, T_from_xyz_yaw, inv_T, pose2d, transform_points
from ..core.rays import CUT, SEEN, SideLimits
from .objects import DeclarationError, spacing_for

FRAMES = 12
FLOOR_CUT = 0.02         # m; thấp hơn mức này coi là sàn
MIN_HEIGHT = 0.04
ROUND = "Vật này gần như tròn, xoay hướng nào cũng giống nhau nên không có góc lệch để đo"


def scan(frames, mount, name: str) -> tp.Template:
    """``mount``: vị trí camera đang dùng (None nếu chưa thấy sàn). Lỗi -> DeclarationError nói cách sửa."""
    C = _median(frames).cloud(max_range=4.0)
    floor = find_floor(finite_points(C.reshape(-1, 3)) @ R_LINK_FROM_OPTICAL.T)
    if floor is not None:
        from ..core.calibration import Mount

        mount = Mount(0.0, 0.0, floor[2], math.degrees(floor[0]), math.degrees(floor[1]), 0.0)
    elif mount is None:
        raise DeclarationError("Chưa thấy mặt sàn: chúc camera xuống một chút rồi quét lại")
    T = replace(mount, x=0.0, y=0.0, yaw_deg=0.0).T_base_optical()
    P = transform_points(T, C.reshape(-1, 3)).reshape(C.shape)
    S = _center_object(P, T)
    x, y, yaw, flat = _front(S)
    T_obj = inv_T(T_from_xyz_yaw(x, y, 0.0, yaw))
    Q = transform_points(T_obj, S)
    lo, hi = Q.min(axis=0), Q.max(axis=0)
    voxel = spacing_for(float(hi[1] - lo[1]))
    # Mặt trên pallet nhìn gần như ngang: hiện thành từng hàng điểm cách xa nhau, không liền vào cụm. Nằm trong lòng
    # vật thì vẫn là của vật; thiếu chúng thì lúc đo chúng bị coi là vật lạ.
    Q = transform_points(T_obj, np.vstack([finite_points(P.reshape(-1, 3)), _between_rows(P, voxel)]))
    Q = Q[((Q >= lo) & (Q <= hi)).all(axis=1)]
    t = tp.template_from_points(Q, transform_points(T_obj, T[:3, 3].reshape(1, 3))[0], voxel=voxel, name=name,
                                meta={"source": "scan", "flat": flat, "open_top": True})
    _try(t, P, T, (x, y, yaw))
    return t


def _median(frames) -> DepthFrame:
    """Trung vị từng pixel; pixel lúc có lúc không (mép vật) thì bỏ."""
    Z = np.stack([np.nan_to_num(f.depth) for f in frames])
    seen = (Z > 0).sum(axis=0) >= 0.7 * len(Z)
    Z = np.sort(np.where(Z > 0, Z, np.inf), axis=0)
    k = ((np.isfinite(Z).sum(axis=0) - 1) // 2).clip(0)
    mid = np.take_along_axis(Z, k[None], axis=0)[0]
    return DepthFrame(np.where(seen, mid, 0.0).astype(np.float32), frames[-1].rays, frames[-1].stamp)


def _center_object(P: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Các điểm (N, 3) của vật gần nhất nằm ở giữa hình, tách theo bề mặt liền nhau trong ảnh. ``T``: vị trí camera."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    h, w = P.shape[:2]
    with np.errstate(invalid="ignore"):
        ok = np.isfinite(P).all(axis=2) & (P[..., 2] > FLOOR_CUT)
    ids = np.arange(h * w).reshape(h, w)
    ends = []
    for a, b in ((np.s_[:, :-1], np.s_[:, 1:]), (np.s_[:-1], np.s_[1:])):
        near = np.linalg.norm(np.nan_to_num(P[a] - P[b], nan=9.0), axis=2) < 0.02 + 0.015 * np.nan_to_num(P[a][..., 0])
        both = ok[a] & ok[b] & near
        ends.append((ids[a][both], ids[b][both]))
    i, j = (np.concatenate(e) for e in zip(*ends))
    _, label = connected_components(coo_matrix((np.ones(len(i), np.int8), (i, j)), (h * w, h * w)), directed=False)
    label = np.where(ok.ravel(), label, -1)
    found, cut = [], []
    for k, n in zip(*np.unique(label[label >= 0], return_counts=True)):
        if n < 100:
            continue
        m = label == k
        S, (row, col) = P.reshape(-1, 3)[m], np.divmod(ids.ravel()[m], w)
        a, x = np.arctan2(S[:, 1], S[:, 0]), np.percentile(S[:, 0], 10)
        if row.min() < 3:
            cut.append((x, S[:, 1].min(), S[:, 1].max()))
        if S[:, 2].max() >= MIN_HEIGHT and a.min() < math.radians(4) and a.max() > -math.radians(4):
            found.append((x, S, row, col))
    if not found:
        raise DeclarationError("Không thấy vật ở giữa hình: đặt vật ngay trước camera, cách 1 đến 2 m")
    x, S, row, col = min(found, key=lambda f: f[0])
    # Mép trái ảnh của camera stereo có một dải mù: vật bị cắt ở đó thì cột ngoài cùng không chạm mép ảnh.
    first = np.unique(row, return_index=True)[1]
    ends = SideLimits(P.reshape(-1, 3), T[:3, 3], T[:3, :3]).cuts(S[first], S[np.r_[first[1:], len(S)] - 1])
    if col.min() < 3 or col.max() > w - 4 or max((how == CUT).mean() for how in ends) > 0.5:
        raise DeclarationError("Vật tràn ra ngoài hình: lùi camera ra xa hơn, và để vật cách đồ xung quanh "
                               "ít nhất 10 cm")
    # Bàn đứng gần: hai chân trước chỉ nối với mặt bàn ở phía trên khung hình, nên thành cụm khác và bị bỏ sót.
    if row.min() < 3 and any(o < x and lo < S[:, 1].max() and hi > S[:, 1].min() for o, lo, hi in cut):
        raise DeclarationError("Vật bị cắt ở mép trên của hình: lùi camera ra xa hơn rồi quét lại")
    if max((how != SEEN).mean() for how in ends) > 0.5:
        raise DeclarationError("Có đồ đứng trước che mất mép vật: dọn đi rồi quét lại")
    return S


def _between_rows(P: np.ndarray, step: float) -> np.ndarray:
    """Điểm nội suy giữa hai hàng pixel kề nhau cùng nằm trên một mặt ngang, cách nhau tới 15 cm."""
    a, b = P[:-1].reshape(-1, 3), P[1:].reshape(-1, 3)
    with np.errstate(invalid="ignore"):
        gap = np.linalg.norm(b - a, axis=1)
        m = (gap > step) & (gap < 0.15) & (np.abs(a[:, 2] - b[:, 2]) < 0.01)
    a, way, gap = a[m], (b - a)[m], gap[m]
    return np.vstack([np.zeros((0, 3))] + [(a + way * (s / gap)[:, None])[gap > s] for s in np.arange(step, 0.15, step)])


def _front(S: np.ndarray):
    """(x, y, yaw, có mặt phẳng không) của tâm mặt trước vật."""
    P, _ = voxel_downsample(S, 0.01)
    N = estimate_normals(P, k=14, viewpoint=(0.0, 0.0, 0.3))
    to_cam = -P[:, :2].mean(axis=0)
    to_cam /= np.linalg.norm(to_cam)
    wall = np.abs(N[:, 2]) < 0.4
    W, best, normal = P[wall][:, :2], np.zeros(0, bool), to_cam
    rng = np.random.default_rng(0)
    for _ in range(300 if len(W) > 30 else 0):           # đường thẳng (nhìn từ trên) qua nhiều điểm nhất
        a, b = W[rng.choice(len(W), 2, replace=False)]
        d = np.array([a[1] - b[1], b[0] - a[0]])
        n = np.linalg.norm(d)
        if n < 0.03:
            continue
        d = d / n if d @ to_cam > 0 else -d / n
        if d @ to_cam < math.cos(math.radians(50)):
            continue
        inside = np.abs((W - a) @ d) < 0.008
        if inside.sum() > best.sum():
            best, normal = inside, d
    flat = len(W) > 30 and best.sum() >= max(20, 0.3 * len(W))
    if flat:                                             # khớp lại bằng mọi điểm trên mặt đó
        F = W[best]
        d = np.linalg.eigh(np.cov(F.T))[1][:, 0]
        normal = d if d @ to_cam > 0 else -d
        face = F
    else:
        normal, face = to_cam, P[:, :2]
    if _is_round(W):
        raise DeclarationError(ROUND)
    side = np.array([-normal[1], normal[0]])
    x = np.median(face @ normal) if flat else np.percentile(P[:, :2] @ normal, 98)
    y = np.percentile(face @ side, (0.5, 99.5)).mean()
    o = x * normal + y * side
    return float(o[0]), float(o[1]), math.atan2(-normal[1], -normal[0]), bool(flat)


def _is_round(W: np.ndarray) -> bool:
    """Các mặt đứng (nhìn từ trên) nằm trên một cung tròn: trụ, thùng phuy."""
    if len(W) < 30:
        return False
    M = W.mean(axis=0)
    A = np.c_[2 * (W - M), np.ones(len(W))]
    (a, b, c), *_ = np.linalg.lstsq(A, ((W - M) ** 2).sum(axis=1), rcond=None)
    r = math.sqrt(max(c + a * a + b * b, 0.0))
    d = W - M - (a, b)                                   # từ tâm cung tới từng điểm
    turn = np.ptp(np.arctan2(b * d[:, 0] - a * d[:, 1], -d @ (a, b)))       # cung thấy được rộng bao nhiêu
    return r < 1.5 and np.std(np.hypot(*d.T) - r) < 0.006 and turn > math.radians(60)


def _try(t, P, T, expected) -> None:
    """Đo lại chính cảnh vừa quét bằng mẫu mới: không ra đúng chỗ cũ thì mẫu này không dùng được."""
    det = DockPoseEstimator(t, EstimatorParams.for_object(t)).process(finite_points(P.reshape(-1, 3)), T[:3, 3],
                                                                      R_base_optical=T[:3, :3])
    if det.status == Status.OK:
        x, y, yaw = pose2d(det.T_base_obj)
        turn = abs(math.degrees(math.remainder(yaw - expected[2], 2 * math.pi)))
        if math.hypot(x - expected[0], y - expected[1]) < 0.03 and turn < 2.0:
            return
    if det.status == Status.DEGENERATE or (det.status == Status.OK and turn >= 2.0):
        raise DeclarationError(ROUND)
    raise DeclarationError("Đã quét nhưng đo thử lại chưa khớp: để vật cách đồ xung quanh ít nhất 10 cm, quay mặt "
                           f"phẳng nhất về camera rồi quét lại ({det.message or 'lệch vị trí'})")
