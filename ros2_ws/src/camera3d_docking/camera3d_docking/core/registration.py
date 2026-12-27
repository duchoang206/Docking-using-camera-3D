"""Khớp template với đám mây cảnh: ICP point-to-plane + thành phần tiếp tuyến.

Ẩn số: T_obj_base (đưa điểm cảnh về frame vật). Mỗi vòng nhân trái một bước nhỏ ΔT
trong frame vật với các bậc tự do chọn được (mặc định x, y, z, yaw — vật đứng trên sàn).

Chi phí cho mỗi tương ứng (q điểm cảnh, m điểm template, n pháp tuyến, e = q - m):
    w·(n·e)² + ε·w_t·‖e‖²
Riêng point-to-plane sẽ trượt ngang khi mặt vật nhìn thẳng vào camera; số hạng tiếp
tuyến ε kéo theo các mép/hốc nên khử được trượt đó.

Tối ưu cho CPU yếu: tương ứng tra bằng LƯỚI TÍNH SẴN (O(1)/điểm) ở các tầng thô,
KD-tree chính xác ở tầng cuối.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .cloud import crop_box_mask
from .geometry import inv_T, make_T, rot_z, skew, so3_exp, transform_points
from .rays import CUT, SEEN

# chỉ số cột trong vector tham số [tx, ty, tz, rx, ry, rz]
_DOF = {"xy_yaw": (0, 1, 5), "xyz_yaw": (0, 1, 2, 5), "6dof": (0, 1, 2, 3, 4, 5)}


class NearestTemplateGrid:
    """Lưới 3D chứa chỉ số điểm template gần nhất với tâm mỗi ô -> tra cứu O(1).

    Sai số so với KD-tree chính xác <= 0.87 * res (nửa đường chéo ô).
    """

    def __init__(self, points, resolution: float = 0.01, margin: float = 0.25,
                 max_cells: int = 4_000_000):
        from scipy.spatial import cKDTree

        P = np.asarray(points, dtype=np.float64)
        lo = P.min(axis=0) - margin
        hi = P.max(axis=0) + margin
        res = float(resolution)
        while True:
            dims = np.ceil((hi - lo) / res).astype(np.int64)
            if int(np.prod(dims)) <= max_cells:
                break
            res *= 1.2
        self.lo, self.res, self.dims = lo, res, dims
        tree = cKDTree(P)
        grid = np.empty(tuple(int(d) for d in dims), dtype=np.int32)
        ys = lo[1] + (np.arange(dims[1]) + 0.5) * res
        zs = lo[2] + (np.arange(dims[2]) + 0.5) * res
        YY, ZZ = np.meshgrid(ys, zs, indexing="ij")
        yz = np.c_[YY.ravel(), ZZ.ravel()]
        chunk = max(1, 1_000_000 // len(yz))
        for i0 in range(0, int(dims[0]), chunk):
            xs = lo[0] + (np.arange(i0, min(int(dims[0]), i0 + chunk)) + 0.5) * res
            C = np.c_[np.repeat(xs, len(yz)), np.tile(yz, (len(xs), 1))]
            _, idx = tree.query(C, workers=-1)
            grid[i0:i0 + len(xs)] = idx.reshape(len(xs), dims[1], dims[2])
        self.grid = grid

    def query(self, Q) -> np.ndarray:
        """Chỉ số điểm template gần nhất cho mỗi điểm Q; -1 nếu nằm ngoài lưới."""
        ijk = np.floor((np.asarray(Q, dtype=np.float64) - self.lo) / self.res).astype(np.int64)
        ok = ((ijk >= 0) & (ijk < self.dims)).all(axis=1)
        out = np.full(len(ijk), -1, dtype=np.int64)
        if ok.any():
            k = ijk[ok]
            out[ok] = self.grid[k[:, 0], k[:, 1], k[:, 2]]
        return out


@dataclass
class IcpParams:
    max_corr_dists: tuple = (0.15, 0.06, 0.03)   # khoảng cách tương ứng tối đa từng tầng (m)
    max_iters: int = 15                          # số vòng tối đa mỗi tầng
    dof: str = "xyz_yaw"                         # "xy_yaw" | "xyz_yaw" | "6dof"
    tangent_weight: float = 0.0                  # ε số hạng tiếp tuyến (đo thực nghiệm: không lợi, chậm hơn)
    kernel: str = "tukey"                        # "tukey" | "huber" | "none"
    kernel_min_scale: float = 0.01               # tỷ lệ nhỏ nhất của kernel bền vững (m)
    lm_lambda: float = 1e-4                      # giảm chấn Levenberg–Marquardt
    eps_t: float = 1e-4                          # điều kiện hội tụ tịnh tiến (m)
    eps_r: float = 1e-4                          # điều kiện hội tụ quay (rad)
    max_step_t: float = 0.05                     # giới hạn bước tịnh tiến mỗi vòng (m)
    max_step_r: float = math.radians(5.0)        # giới hạn bước quay mỗi vòng
    exact_final_stage: bool = True               # tầng cuối dùng KD-tree chính xác
    min_corr: int = 30                           # số tương ứng tối thiểu
    inlier_dist: float = 0.02                    # |n·e| < inlier_dist là inlier
    coverage_radius: float = 0.03                # bán kính tính coverage
    coverage_min_z: float = -1e9                 # bỏ điểm template thấp hơn (đã bị cắt sàn)
    coverage_min_view_cos: float = 0.26          # bỏ mặt nhìn quá xiên (> ~75°) khỏi coverage
    crop_margin: float = 0.2                     # cắt cảnh quanh hộp bao template (theo x)
    side_margin: float = 0.05                    # như trên, theo y: hẹp để vật kề không kéo lệch ngang
    metric_margin: float = 0.05                  # vùng cảnh dùng tính chỉ số chất lượng
    top_margin: float = 0.015                    # bỏ điểm cao hơn đỉnh template quá mức này: hàng
                                                 # chồng trên pallet, tường phía sau (vật đứng trên
                                                 # sàn đã cân bằng nên độ cao đỉnh biết trước)
    z_prior: float = 0.05                        # kéo z về sàn, trọng số so với tổng các điểm: khi hàng
                                                 # che mặt trên thì không còn điểm nào giữ độ cao
    free_radius: float = 0.020                   # điểm cảnh gần mẫu "phải trống" hơn mức này = bị chắn
    cov_inflation: float = 25.0                  # phóng đại hiệp phương sai ICP (thận trọng)
    obs_shift: float = 0.03                      # dịch thử ngang khi đo khả năng quan sát (m)
    obs_yaw: float = math.radians(1.5)           # xoay thử khi đo khả năng quan sát
    min_observability: float = 0.008             # dưới ngưỡng -> suy biến
    min_side_points: int = 12                    # thấy hông vật ít hơn mức này thì lệch ngang của vật mặt
                                                 # phẳng lấy từ hai mép trái/phải của mặt trước
    edge_sigma: float = 0.006                    # sai số lệch ngang đo từ hai mép (m; một mép: lớn hơn 1.4 lần)


@dataclass
class IcpResult:
    T_base_obj: np.ndarray
    converged: bool = False
    iterations: int = 0
    rmse: float = float("inf")
    inlier_ratio: float = 0.0
    coverage: float = 0.0                        # tỷ lệ phần đáng lẽ thấy được của mẫu có điểm cảnh ở đó
    coverage_all: float = 0.0                    # như trên, tính cả phần nằm ngoài khung hình
    n_corr: int = 0
    cov_xyyaw: np.ndarray = field(default_factory=lambda: np.eye(3))
    sigma_xy: float = float("inf")
    sigma_yaw: float = float("inf")
    observability: float = 0.0                   # xê dịch thử thì khớp kém đi bao nhiêu, lấy phía yếu hơn
    observability_mean: float = 0.0              # ... lấy trung bình hai phía: ít bị một khung nhiễu kéo lệch
    degenerate: bool = True
    blocked: float = 0.0                         # tỷ lệ vùng phải trống (hốc càng) có điểm cảnh
    front: float = 0.0                           # tỷ lệ mặt trước vật có điểm cảnh ở đó
    extra_width: float = 0.0                     # mặt trước vật thật dài hơn mẫu bao nhiêu (m)
    extra_height: float = 0.0                    # ... cao hơn mẫu bao nhiêu (m)
    edges: int = 0                               # số mép mặt trước đã dùng để lấy lệch ngang (0-2)
    width_error: float = 0.0                     # bề rộng đo từ hai mép trừ bề rộng mẫu (m); 0: không đo được
    matched: np.ndarray | None = None            # (N,) bool: điểm cảnh nào nằm đúng trên bề mặt mẫu
    unknown_hole: bool = False                   # không tia lidar nào đi vào hốc nào: không biết trống hay đặc
    pierced: float = 0.0                         # tỷ lệ mặt trước vật bị tia lidar đi xuyên qua

    @property
    def score(self) -> float:
        return float(self.coverage * self.inlier_ratio)


def _scene_box(template, margin: float, p: IcpParams):
    """Hộp (lo, hi) trong frame vật để cắt cảnh; phía trên chỉ chừa ``top_margin``."""
    lo, hi = template.bounds
    side = min(margin, p.side_margin)
    return lo - (margin, side, margin), hi + (margin, side, p.top_margin)


def _robust_weights(u: np.ndarray, kernel: str) -> np.ndarray:
    a = np.abs(u)
    if kernel == "tukey":
        return np.where(a < 1.0, (1.0 - a * a) ** 2, 0.0)
    if kernel == "huber":
        return np.where(a <= 1.0, 1.0, 1.0 / np.maximum(a, 1e-12))
    return np.ones_like(u)


def _kernel_scale(r: np.ndarray, p: IcpParams, dmax: float) -> float:
    """Tỷ lệ kernel bền vững cho tầng có khoảng tương ứng ``dmax``.

    - Đo độ lớn residual QUANH 0 (median |r|), không quanh trung vị: khi còn lệch hệ thống
      (mọi r ≈ 10 cm) MAD-quanh-trung-vị rất nhỏ và sẽ loại hết mọi điểm -> ICP đứng yên.
    - Không nhỏ hơn ``dmax`` của tầng (annealing thô -> tinh): các điểm ở mép/hốc mang thông
      tin ngang có residual lớn hơn đa số điểm mặt trước; kernel quá hẹp sẽ loại chúng.
    """
    med = float(np.median(np.abs(r))) if len(r) else 0.0
    c = 4.685 if p.kernel == "tukey" else 1.345
    return max(c * 1.4826 * med, p.kernel_min_scale, dmax)


def _correspond(Q, template, tree, nn, exact, dmax):
    """Trả (q, chỉ số template) cho các điểm có tương ứng trong vòng dmax."""
    if exact or nn is None:
        d, idx = tree.query(Q, distance_upper_bound=dmax)
        ok = np.isfinite(d)
        return Q[ok], idx[ok]
    idx = nn.query(Q)
    ok = idx >= 0
    q, idx = Q[ok], idx[ok]
    e = q - template.points[idx]
    ok = np.einsum("ij,ij->i", e, e) <= dmax * dmax
    return q[ok], idx[ok]


def _drop_hidden(q, idx, template, cam_obj):
    """Bỏ tương ứng tới mặt template QUAY LƯNG về camera: camera không thể đo được mặt đó, nên
    điểm cảnh ở gần thực ra thuộc vật bên cạnh (vd. hông thùng hàng cách pallet 5 cm).

    Chỉ dùng ở các tầng thô. Tầng cuối (vài cm) giữ lại, vì mép mặt trước khớp vào mặt hông là
    thông tin ngang DUY NHẤT của vật phẳng nhìn thẳng."""
    m = template.points[idx]
    seen = np.einsum("ij,ij->i", template.normals[idx], cam_obj - m) > 0.0
    return q[seen], idx[seen]


def _normal_equations(q, n, e, r_n, w, wt, eps):
    """H, g cho tham số [t, ω]: chi phí Σ w r_n² + ε Σ w_t ‖e‖²."""
    J = np.hstack([n, np.cross(q, n)])
    Jw = J * w[:, None]
    H = J.T @ Jw
    g = Jw.T @ r_n
    if eps > 0.0:
        sw = float(wt.sum())
        swq = (wt[:, None] * q).sum(axis=0)
        Ht = np.zeros((6, 6))
        Ht[:3, :3] = sw * np.eye(3)
        Ht[:3, 3:] = -skew(swq)
        Ht[3:, :3] = skew(swq)
        Ht[3:, 3:] = float((wt * (q * q).sum(axis=1)).sum()) * np.eye(3) - (q * wt[:, None]).T @ q
        gt = np.zeros(6)
        gt[:3] = (wt[:, None] * e).sum(axis=0)
        gt[3:] = (wt[:, None] * np.cross(q, e)).sum(axis=0)
        H = H + eps * Ht
        g = g + eps * gt
    return H, g


def _profile_cost(q, template, tree, nn, c):
    """Chi phí bình phương cắt ngưỡng (point-to-point) — dùng đo khả năng quan sát."""
    if nn is not None:
        idx = nn.query(q)
        d2 = np.full(len(q), c * c)
        ok = idx >= 0
        diff = q[ok] - template.points[idx[ok]]
        d2[ok] = np.minimum(np.einsum("ij,ij->i", diff, diff), c * c)
    else:
        d, _ = tree.query(q, distance_upper_bound=c)
        d2 = np.where(np.isfinite(d), d * d, c * c)
    return float(d2.mean())


def _gap(y) -> float:
    """Khe rộng hơn mức này giữa hai điểm liền nhau (``y`` đã xếp) là hết vật, không phải điểm thưa."""
    return min(0.04, max(0.02, 3.0 * float(np.percentile(np.diff(y), 80))))


def _solid_run(y, lo: float, hi: float) -> tuple:
    """Lidar: hai đầu của đoạn mặt vật liền mạch chứa giữa mặt; ``y`` đã xếp, vật được đoán nằm trong ``lo``..``hi``.

    Gộp nhiều vòng quét thì vài điểm nhiễu luôn rơi vào khe giữa hai vật, nên khe là chỗ 3 cm liền có ít hơn 1/10 số
    điểm so với trên mặt vật. Đám mây thưa quá, không đếm được, thì phải trống hẳn 4 cm.
    """
    k = np.arange(len(y))

    def around(w):                                               # số điểm trong ``w`` m bên trái, bên phải từng điểm
        return k - np.searchsorted(y, y - w), np.searchsorted(y, y + w, side="right") - k - 1

    before, after = around(0.03)
    inner = (y > lo + 0.05) & (y < hi - 0.05)
    few = int(np.median(after[inner])) // 10 if inner.any() else 0
    if few < 2:
        (before, after), few = around(0.04), 0
    mid = np.searchsorted(y, 0.5 * (lo + hi))
    a, b = np.flatnonzero(before[:mid] <= few), np.flatnonzero(after[mid:] <= few)
    return y[a[-1] if len(a) else 0], y[mid + b[0] if len(b) else -1]


def _front_edges(Q, template, z_min: float, cuts, sparse: bool = False):
    """Đặt mặt trước mẫu vào giữa hai mép thật: (cần dịch ngang bao nhiêu, số mép dùng, sai số bề rộng) m.

    ``Q``: điểm cảnh DÀY (chưa voxel) trong frame vật. ``cuts(mép này, mép kia)``: mép nào không phải mép vật mà chỉ là
    chỗ hình bị cắt, bị vật khác che (``SideLimits.cuts``), để chỉ dùng mép còn lại. Sai số bề rộng 0: không đo được.
    ``sparse``: lidar, mỗi hàng chỉ có vài điểm nên gộp các hàng rộng bằng nhau và lấy nhóm nhiều điểm nhất. Mẫu
    của lidar 2D: mỗi hàng là một chân của vật.
    """
    x0, rows = template.front_rows(z_min)
    S = Q[np.abs(Q[:, 0] - x0) < 0.025]
    row = np.floor(S[:, 2] / 0.02).astype(int)
    if sparse and len(rows) and not template.planar:
        width, which = np.unique(np.round(rows[:, 1:] / 0.02), axis=0, return_inverse=True)
        count = [np.isin(row, np.round(rows[which == k, 0] / 0.02)).sum() for k in range(len(width))]
        same = which == int(np.argmax(count))
        row = np.where(np.isin(row, np.round(rows[same, 0] / 0.02)), 0, -1)
        rows = np.r_[0.0, np.median(rows[same, 1:], axis=0)][None]
    found = []
    for z, y_min, y_max in rows:
        y = np.sort(S[row == round(z / 0.02), 1])
        if len(y) < 4:
            continue
        if sparse and not template.planar:
            first, last = _solid_run(y, y_min, y_max)
        else:
            cut = np.flatnonzero(np.diff(y) > (0.04 if sparse else _gap(y)))     # đoạn liền mạch chứa giữa mặt
            mid = np.searchsorted(y, 0.5 * (y_min + y_max))
            a, b = cut[cut < mid - 1], cut[cut >= mid]
            if template.planar:                                  # chân hẹp, 2-3 điểm: có khi nằm hết về một bên
                mid = int(np.abs(y - 0.5 * (y_min + y_max)).argmin())
                if not y_min - 0.04 < y[mid] < y_max + 0.04:     # không thấy chân này
                    continue
                a, b = cut[cut < mid], cut[cut >= mid]
            first, last = y[a[-1] + 1 if len(a) else 0], y[b[0] if len(b) else -1]
        found.append((z, first, last, y_min, y_max))
    if not found:
        return 0.0, 0, 0.0
    z, first, last, y_min, y_max = np.array(found).T
    left, right = first - y_min, last - y_max
    need = max(1, min(len(rows), 2 if template.planar else max(2, len(rows) // 4)))
    e, ok = [], []
    for side, how in zip((left, right), cuts(*(np.c_[np.full(len(z), x0), y, z] for y in (first, last)))
                         if cuts is not None else np.full((2, len(z)), SEEN)):
        cut = how == CUT
        side[cut | (cut.mean() > 0.5 and not template.planar)] = math.nan      # quá nửa số hàng bị cắt: bỏ cả mép
        real = side[np.isfinite(side) & (how == SEEN)]
        # Mép bị che thì không dùng để đặt mẫu, nhưng vẫn cho biết phần thấy được hẹp hơn khai báo bao nhiêu.
        k = real if len(real) >= need else side[np.isfinite(side)]
        e.append(float(np.median(k)) if len(k) >= need else math.nan)
        ok += e[-1:] if len(real) >= need else []
    if template.planar and len(ok) == 2:                     # bề rộng tính từ chân ngoài cùng tới chân ngoài cùng
        return sum(ok) / 2, 2, right[-1] - left[0]
    return sum(ok) / max(len(ok), 1), len(ok), e[1] - e[0] if np.isfinite(e).all() else 0.0


def _align_by_edges(dense, S, T_ob, template, whole, p, cam, cuts, sparse=False):
    """Vật mặt phẳng nhìn thẳng: point-to-plane không giữ được chiều ngang, nên đặt vật vào giữa hai mép
    đo được. Lấy trung bình HAI mép nên viền bị béo đều hai bên (camera stereo) không gây lệch. ``whole``: mẫu đủ
    mọi mặt; ``template`` có thể đã bỏ phần nhìn quá xiên, đem so bề rộng thì vật bị che nửa vẫn "đúng cỡ".

    Trả (T_ob mới, số mép dùng, sai số bề rộng). Thấy rõ hông vật thì ICP đã chính xác hơn: giữ nguyên pose.
    """
    cam_obj = transform_points(T_ob, cam.reshape(1, 3))[0]
    x0 = template.front_rows(p.coverage_min_z)[0]
    lo, hi = _scene_box(template, p.metric_margin, p)
    Q = transform_points(T_ob, S)
    d, idx = template.kdtree().query(Q[crop_box_mask(Q, lo, hi)], distance_upper_bound=p.inlier_dist)
    m = idx[np.isfinite(d)]
    side = ((np.abs(template.normals[m, 1]) > 0.7) & (template.points[m, 0] > x0 + 0.03)
            & (((cam_obj - template.points[m]) * template.normals[m]).sum(axis=1) > 0.0))
    # ICP có thể để mẫu lệch tới nửa bề rộng, nên phải lấy rộng hơn mẫu nhiều mới thấy đủ hai mép.
    reach = 1.5 * np.abs([lo, hi]).max() + 0.3
    near = np.abs(dense - inv_T(T_ob)[:3, 3])[:, :2].max(axis=1) < reach
    Q = transform_points(T_ob, dense[near].astype(np.float64))
    T_bo = inv_T(T_ob)
    shift, edges, width_error = _front_edges(
        Q, whole, p.coverage_min_z, cuts and (lambda *ends: cuts(*(transform_points(T_bo, E) for E in ends))), sparse)
    if template.planar:
        # Đo 520 lần: tổng ny² của các điểm khớp từ 1 trở lên (thấy hông chân, vách xiên) thì khớp bề mặt lệch ngang
        # nhiều nhất 2.3 mm; dưới 1 thì tới 5 cm, còn hai mép luôn đúng cỡ vài mm.
        sure = float((template.normals[m, 1] ** 2).sum()) >= 2.0
    else:
        sure = int(side.sum()) >= p.min_side_points
    if sure:
        return T_ob, 0, width_error
    return make_T(np.eye(3), (0.0, -shift, 0.0)) @ T_ob, edges, width_error


def icp_point_to_plane(scene_base, template, T_init, params: IcpParams | None = None, nn=None,
                       camera_pos_base=None, dense=None, cuts=None, misses=None, ends=None) -> IcpResult:
    """Khớp ``template`` vào ``scene_base`` (điểm trong base_link) từ pose ban đầu ``T_init``.

    ``T_init``/kết quả là T_base_obj (pose của vật trong base_link). ``nn`` là
    NearestTemplateGrid (tùy chọn, tăng tốc); ``camera_pos_base`` để tính coverage đúng phía.
    ``dense`` (điểm chưa voxel) và ``cuts`` (``SideLimits.cuts``: mép nào bị cắt, bị che) để định vị vật mặt phẳng
    bằng hai mép; bỏ trống thì vật mặt phẳng thường bị báo suy biến. ``misses``: hàm nhận điểm trong base_link,
    trả True ở điểm ngoài khung hình (``View.misses``) để không đòi thấy phần đó. ``ends`` (lidar): hàm cho biết
    tia đi sát từng điểm dừng ở đâu (``RayView.ends``).
    """
    p = params or IcpParams()
    S = np.asarray(scene_base, dtype=np.float64).reshape(-1, 3)
    T_ob = inv_T(np.asarray(T_init, dtype=np.float64))
    lo_c, hi_c = _scene_box(template, p.crop_margin, p)
    z_ref = T_ob[2, 3]
    cols = list(_DOF[p.dof])
    tree = template.kdtree()
    cam = (None if camera_pos_base is None
           else np.asarray(camera_pos_base, dtype=np.float64).reshape(1, 3))
    fit, fit_nn = template, nn
    if template.planar and cam is not None:
        # Lidar 2D, chân xe đẩy dày 5 cm: điểm mặt trước lệch 2.5 cm thì gần hai hông chân ngang với mặt trước.
        # Chỉ khớp vào những mặt lidar thật sự nhìn thấy.
        fit, fit_nn = template.seen_from(transform_points(T_ob, cam)[0], p.coverage_min_view_cos), None
    iters = 0
    converged = False
    n_stages = len(p.max_corr_dists)
    for stage, dmax in enumerate(p.max_corr_dists):
        exact = p.exact_final_stage and stage == n_stages - 1
        stage_conv = False
        for _ in range(p.max_iters):
            Q = transform_points(T_ob, S)
            Q = Q[crop_box_mask(Q, lo_c, hi_c)]
            if len(Q) < p.min_corr:
                break
            q, idx = _correspond(Q, fit, fit.kdtree(), fit_nn, exact, dmax)
            if cam is not None and stage < n_stages - 1 and len(q):
                q, idx = _drop_hidden(q, idx, fit, transform_points(T_ob, cam)[0])
            if len(q) < p.min_corr:
                break
            iters += 1
            n = fit.normals[idx]
            e = q - fit.points[idx]
            r_n = np.einsum("ij,ij->i", n, e)
            w = _robust_weights(r_n / _kernel_scale(r_n, p, dmax), p.kernel)
            wt = w * _robust_weights(np.linalg.norm(e, axis=1) / dmax, "tukey")
            H, g = _normal_equations(q, n, e, r_n, w, wt, p.tangent_weight)
            lam = p.z_prior * float(w.sum())
            H[2, 2] += lam
            g[2] += lam * (T_ob[2, 3] - z_ref)
            Hr = H[np.ix_(cols, cols)]
            Hr = Hr + p.lm_lambda * np.diag(np.diag(Hr)) + 1e-12 * np.eye(len(cols))
            try:
                d = -np.linalg.solve(Hr, g[cols])
            except np.linalg.LinAlgError:
                break
            full = np.zeros(6)
            full[cols] = d
            tn = np.linalg.norm(full[:3])
            if tn > p.max_step_t:
                full[:3] *= p.max_step_t / tn
            rn = np.linalg.norm(full[3:])
            if rn > p.max_step_r:
                full[3:] *= p.max_step_r / rn
            T_ob = make_T(so3_exp(full[3:]), full[:3]) @ T_ob
            if np.linalg.norm(full[:3]) < p.eps_t and np.linalg.norm(full[3:]) < p.eps_r:
                stage_conv = True
                break
        converged = stage_conv
    flat = template.is_flat(p.coverage_min_z)
    if dense is None or cam is None or not (flat or template.planar):
        return _evaluate(S, T_ob, template, tree, nn, p, cols, camera_pos_base, iters, converged, 0, misses, ends)
    T_ob, edges, width_error = _align_by_edges(dense, S, T_ob, fit, template, p, cam, cuts, ends is not None)
    # Mép kia bị vật khác che vài cm: phần thấy được vừa cỡ khai báo thì một mép thật là đủ biết vật nằm đâu.
    located = edges == 2 or (edges == 1 and width_error != 0.0 and width_error < 0.015)
    res = _evaluate(S, T_ob, template, tree, nn, p, cols, camera_pos_base, iters, converged, edges, misses, ends,
                    located)
    res.width_error = width_error
    if flat:
        res.extra_width = 0.0                                     # đã gồm cả trường hợp dài hơn mẫu
    return res


def _extra_width(Q, front, link: float = 0.04) -> float:
    """Mặt trước vật thật còn kéo dài LIỀN MẠCH ra ngoài mép mẫu bao xa (m), lấy bên dài hơn.

    Pallet rộng 1.0 m vẫn khớp đẹp với mẫu 0.8 m, nhưng mẫu có thể nằm lệch hẳn sang một bên (đo: tới
    37 cm). Chỉ xét nửa trên của mặt trước để không tính rác trên sàn. Dài hơn 3/4 bề rộng mẫu thì đó
    là vật khác đứng kề (dãy pallet, kệ nhiều khoang) chứ không phải chính vật này. Vật mặt phẳng thì
    không phân biệt được hai vật áp sát với một vật rộng gấp đôi, nên dùng ``_front_edges`` thay cho hàm này.
    """
    lo, hi = front.min(axis=0), front.max(axis=0)
    near = np.abs(Q[:, 0] - 0.5 * (lo[0] + hi[0])) < 0.03
    if hi[2] - lo[2] > 1e-6:                                     # lidar 2D chỉ có một độ cao: lấy hết
        near &= (Q[:, 2] > 0.5 * (lo[2] + hi[2])) & (Q[:, 2] < hi[2] - 0.01)
    y, extra = Q[near, 1], 0.0
    for side, edge in ((y, hi[1]), (-y, -lo[1])):
        side = np.sort(side[side > edge - link])
        if len(side):
            cut = np.flatnonzero(np.diff(side) > link)
            reach = float(side[cut[0]] if len(cut) else side[-1]) - edge
            if reach < 0.75 * (hi[1] - lo[1]):
                extra = max(extra, reach)
    return extra


def _extra_height(Q, front, link: float = 0.04) -> float:
    """Mặt trước vật thật còn kéo LIỀN MẠCH lên trên đỉnh mẫu bao xa (m)."""
    lo, hi = front.min(axis=0), front.max(axis=0)
    mid, half = 0.5 * (lo[1] + hi[1]), 0.35 * (hi[1] - lo[1])
    z = np.sort(Q[(np.abs(Q[:, 0] - 0.5 * (lo[0] + hi[0])) < 0.03) & (np.abs(Q[:, 1] - mid) < half)
                  & (Q[:, 2] > hi[2] - link), 2])
    if not len(z):
        return 0.0
    cut = np.flatnonzero(np.diff(z) > link)
    return max(0.0, float(z[cut[0]] if len(cut) else z[-1]) - hi[2])


def _blocked_by_rays(free, hole, ends, T_ob, z_min: float) -> tuple:
    """Lidar: mỗi tia đi vào miệng hốc thì DỪNG ngay ở đó hay đi tiếp? Chính xác hơn đếm điểm vì tia thưa và nhiễu.

    Trả (tỷ lệ dừng của hốc bị chắn nhiều nhất, không hốc nào có đủ tia đi vào). Hốc ngoài tầm quét (tầng trên của
    kệ) thì bỏ qua: chỉ cần một hốc trống thật là đủ biết không phải thùng đặc.
    """
    mouth = free[:, 0]
    E = transform_points(T_ob, ends(transform_points(inv_T(T_ob), mouth)))
    depth = E[:, 0] - mouth[:, 0]
    with np.errstate(invalid="ignore"):                          # NaN: không có tia
        entered = depth > -0.05                                   # dừng trước nữa: vật khác che miệng hốc
        stopped = entered & (depth < 0.10) & (E[:, 2] > z_min)    # rơi xuống sàn trong hốc thì hốc vẫn trống
    holes = [k for k in (entered & (hole == h) for h in np.unique(hole)) if k.sum() >= 4]
    return max((float(stopped[k].mean()) for k in holes), default=0.0), not holes


def _pierced(solid, tile, ends, T_ob) -> float:
    """Lidar: tỷ lệ ô của mặt trước vật mà tia ĐI XUYÊN QUA thay vì dừng lại. Đúng vật thì gần như bằng 0; khớp nhầm
    vào một phần của vật khác, hoặc khai sai kích thước, thì có khối gỗ hay chân xe nằm giữa khoảng không."""
    E = transform_points(T_ob, ends(transform_points(inv_T(T_ob), solid)))
    asked = np.isfinite(E[:, 0])
    n = np.bincount(tile[asked], minlength=tile.max() + 1)
    through = np.bincount(tile[asked], (E[asked, 0] - solid[asked, 0]) > 0.06, minlength=len(n))
    known = n >= 4
    return float((through[known] > 0.5 * n[known]).mean()) if known.any() else 0.0


def ray_stops(S, ends, T_bo) -> tuple:
    """Lidar: vật đứng ở ``T_bo`` thì tia tới từng điểm ``S`` trên mặt vật (dừng ngay ở đó, đi xuyên qua); cả hai cùng
    False: không có tia nào, hoặc tia bị vật khác chắn trước đó."""
    with np.errstate(invalid="ignore"):
        depth = (transform_points(inv_T(T_bo), ends(transform_points(T_bo, S))) - S)[:, 0]
        return np.abs(depth) <= 0.06, depth > 0.06


def front_support(template, poses, ends, z_min: float) -> np.ndarray:
    """Lidar: chấm nhanh nhiều chỗ đứng giả định của vật, không cần khớp ICP: trong các tia tới mặt trước, tỷ lệ tia
    DỪNG ở đó trừ tỷ lệ tia đi xuyên qua (1: đúng là có mặt trước ở đó; 0: không biết; âm: chỗ đó trống)."""
    solid = template.solid_samples(z_min)[0]
    solid = solid[:: max(1, len(solid) // 60)]
    if not len(solid) or not len(poses):
        return np.zeros(len(poses))
    E = ends(np.vstack([transform_points(T, solid) for T in poses])).reshape(len(poses), -1, 3)
    out = np.zeros(len(poses))
    for k, (T, e) in enumerate(zip(poses, E)):
        depth = (transform_points(inv_T(T), e) - solid)[:, 0]
        depth = depth[np.isfinite(depth)]
        if len(depth) >= 4:
            out[k] = np.mean(np.abs(depth) < 0.06) - np.mean(depth > 0.06)
    return out


def _evaluate(S, T_ob, template, tree, nn, p, cols, camera_pos_base, iters, converged, edges=0, misses=None,
              ends=None, located=False):
    """Chỉ số chất lượng, hiệp phương sai, khả năng quan sát tại nghiệm. ``located``: mép vật đã cho biết lệch ngang."""
    T_bo = inv_T(T_ob)
    res = IcpResult(T_base_obj=T_bo, converged=converged, iterations=iters, edges=edges)
    Q = transform_points(T_ob, S)
    near = crop_box_mask(Q, *_scene_box(template, p.metric_margin, p))
    q = Q[near]
    res.matched = np.zeros(len(Q), dtype=bool)
    if len(q) < p.min_corr:
        res.converged = False
        return res
    d, idx = tree.query(q)
    n = template.normals[idx]
    e = q - template.points[idx]
    r_n = np.einsum("ij,ij->i", n, e)
    inl = (d < 1.5 * p.inlier_dist) & (np.abs(r_n) < p.inlier_dist)
    res.inlier_ratio = float(inl.mean())
    res.matched[np.flatnonzero(near)[inl]] = True
    res.rmse = float(np.sqrt(np.mean(r_n[inl] ** 2))) if inl.any() else float("inf")
    from scipy.spatial import cKDTree

    scene_tree = cKDTree(q)
    # --- vùng phải trống: tỷ lệ cột (y, z) có điểm cảnh, lấy hốc BỊ CHẮN NHIỀU NHẤT (càng xe
    #     nâng cần mọi hốc đều trống) -> loại thùng đặc và hốc có vật chắn
    free, hole = template.free_samples(p.coverage_min_z, 0.04 if ends is None else 0.025)
    if len(free) and ends is not None:
        res.blocked, res.unknown_hole = _blocked_by_rays(free, hole, ends, T_ob, p.coverage_min_z)
    elif len(free):
        dd, _ = scene_tree.query(free.reshape(-1, 3), distance_upper_bound=p.free_radius)
        hit = np.isfinite(dd).reshape(free.shape[:2]).any(axis=1)
        res.blocked = max(float(hit[hole == h].mean()) for h in np.unique(hole))
    # --- mặt trước phải có thật: khớp phần PHÍA SAU của mẫu (hàng khối thứ hai của pallet, vách
    #     cuối của dock chữ V) vào một thùng đặc thì mọi chỉ số khác vẫn đẹp
    front = template.front_points(p.coverage_min_z)
    if len(front):
        dd, _ = scene_tree.query(front, distance_upper_bound=p.coverage_radius)
        looked = slice(None) if ends is None else ~misses(transform_points(T_bo, front))
        seen = np.isfinite(dd)[looked]
        if template.planar:                                       # lidar 2D: đếm số chân thấy được, không đếm điểm
            legs = template.front_rows(p.coverage_min_z)[1]
            res.front = float(np.mean([seen[(front[:, 1] >= a) & (front[:, 1] <= b)].mean() > 0.5 for _, a, b in legs])
                              if len(legs) else seen.mean())
        else:
            res.front = float(seen.mean()) if len(seen) > 0.05 * len(front) else 0.0
        res.extra_width = _extra_width(Q, front)
        res.extra_height = _extra_height(Q, front)
        if ends is not None:
            solid, tile = template.solid_samples(p.coverage_min_z)
            res.pierced = _pierced(solid, tile, ends, T_ob) if len(solid) else 0.0
    # --- coverage: tỷ lệ điểm template (quay về camera) có điểm cảnh gần
    cand = template.points[:, 2] >= p.coverage_min_z
    if camera_pos_base is not None:
        cam_obj = transform_points(T_ob, np.asarray(camera_pos_base, dtype=float).reshape(1, 3))[0]
        cand &= template.facing_mask(cam_obj, p.coverage_min_view_cos)
    if cand.any():
        C = template.points[cand]
        if ends is not None:
            C = C[:: max(1, len(C) // 500)]                       # hỏi từng tia thì chậm hơn, 500 chỗ là đủ
        dd, _ = scene_tree.query(C, distance_upper_bound=p.coverage_radius)
        hit = np.isfinite(dd)
        res.coverage = res.coverage_all = float(hit.mean())
        if misses is not None:
            inside = ~misses(transform_points(T_bo, C))
            res.coverage = float(hit[inside].mean()) if inside.any() else 0.0
    # --- hiệp phương sai từ Hessian tại nghiệm (tương ứng chính xác, tầng cuối)
    dmax = p.max_corr_dists[-1]
    sel = d <= dmax
    res.n_corr = int(sel.sum())
    if res.n_corr >= p.min_corr:
        qs, ns, es, rs = q[sel], n[sel], e[sel], r_n[sel]
        w = _robust_weights(rs / _kernel_scale(rs, p, dmax), p.kernel)
        wt = w * _robust_weights(np.linalg.norm(es, axis=1) / dmax, "tukey")
        H, _ = _normal_equations(qs, ns, es, rs, w, wt, p.tangent_weight)
        Hr = H[np.ix_(cols, cols)] + 1e-12 * np.eye(len(cols))
        dof_eff = max(float(w.sum()) - len(cols), 1.0)
        sigma2 = max(float((w * rs * rs).sum()) / dof_eff, (0.002) ** 2)
        if edges:                                 # lệch ngang (y vật) còn được đo riêng từ hai mép
            Hr[1, 1] += sigma2 * p.cov_inflation / p.edge_sigma ** 2 * edges / 2
        C = np.zeros((6, 6))
        try:
            C[np.ix_(cols, cols)] = np.linalg.inv(Hr) * sigma2 * p.cov_inflation
        except np.linalg.LinAlgError:
            C[np.ix_(cols, cols)] = np.eye(len(cols))
        R = T_bo[:3, :3]
        J = np.zeros((3, 6))
        J[0, :3] = -R[0]
        J[1, :3] = -R[1]
        J[2, 3:] = -R[2]
        cov = J @ C @ J.T
        res.cov_xyyaw = 0.5 * (cov + cov.T) + np.diag([1e-10, 1e-10, 1e-12])
        res.sigma_xy = float(math.sqrt(max(np.linalg.eigvalsh(res.cov_xyyaw[:2, :2]).max(), 0.0)))
        res.sigma_yaw = float(math.sqrt(max(res.cov_xyyaw[2, 2], 0.0)))
    # --- khả năng quan sát: chi phí có tăng khi dịch ngang / xoay thử không?
    c = p.coverage_radius
    f0 = _profile_cost(q, template, tree, nn, c)
    shift = np.array([0.0, p.obs_shift, 0.0])
    f_y = [_profile_cost(q + k * shift, template, tree, nn, c) for k in (-1, 1)]
    f_r = [_profile_cost(q @ rot_z(k * p.obs_yaw).T, template, tree, nn, c) for k in (1, -1)]
    # Lệch ngang đã lấy từ hai mép thì chỉ còn phải hỏi góc xoay có quan sát được không. Chỉ thấy một mép thì chưa đủ:
    # đứng sát thùng rộng, "mép" đó có khi là chỗ khung hình cắt ngang, và lệch ngang sai tới 20 cm.
    asked = [f_r] if located else [f_y, f_r]
    res.observability = float(min(min(f) for f in asked) - f0) / (c * c)
    res.observability_mean = float(min(sum(f) / 2 for f in asked) - f0) / (c * c)
    res.degenerate = bool(res.observability < p.min_observability)
    return res
