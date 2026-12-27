"""Pipeline ước lượng pose vật cần dock từ đám mây điểm (thuần numpy/scipy, không ROS).

Mỗi khung:  cân bằng sàn (RANSAC) -> cắt ROI + xóa sàn -> voxel
            -> [bám: ICP từ pose dự đoán]  hoặc  [mất dấu: tìm kiếm tương quan -> ICP top-k]
            -> cổng chất lượng (coverage, inlier, rmse, sigma, suy biến, mơ hồ)
Nguyên tắc: thà trả trạng thái "không chắc chắn" còn hơn trả pose sai.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from .cloud import crop_box_mask, finite_points, fit_plane_ransac, leveling_transform, voxel_downsample
from .geometry import T_from_xyz_yaw, inv_T, make_T, pose2d, so3_exp, transform_points, wrap_angle
from .rays import RayView, SideLimits
from .registration import IcpParams, front_support, icp_point_to_plane, ray_stops
from .search import CorrelativeSearch, SearchParams


class Status(str, Enum):
    OK = "OK"
    NO_POINTS = "NO_POINTS"
    NOT_FOUND = "NOT_FOUND"
    LOW_QUALITY = "LOW_QUALITY"
    DEGENERATE = "DEGENERATE"
    AMBIGUOUS = "AMBIGUOUS"
    BLOCKED = "BLOCKED"          # chỗ phải trống (hốc càng) lại có vật: thùng đặc / hốc bị chắn
    BLIND = "BLIND_HOLD"         # quá gần, mặt trước vật ra khỏi tầm nhìn: đi tiếp bằng odometry


@dataclass
class QualityParams:
    min_coverage: float = 0.35
    min_inlier_ratio: float = 0.7          # đo: đúng >= 0.76 kể cả khi mép nhòe, thùng giả dock chữ V ~0.65
    max_rmse: float = 0.015
    max_sigma_xy: float = 0.02
    max_sigma_yaw_deg: float = 1.5
    max_blocked: float = 0.8               # tỷ lệ vùng phải trống được phép có điểm (> 1: tắt). Đo:
                                           # thùng đặc 1.00, pallet thật bị nhòe mép tới ~0.8
    max_dz: float = 0.018                  # vật đứng trên sàn: |z| lớn hơn là khớp nhầm vật khác
    min_front: float = 0.25                # tỷ lệ mặt trước vật phải thấy được (đo: đúng >= 0.41, sai 0)
    max_extra_width: float = 0.05          # mặt trước vật thật được dài hơn mẫu bao nhiêu (m)
    max_extra_height: float = 9.0          # ... được cao hơn mẫu bao nhiêu; pallet luôn có hàng ở trên
    max_pierced: float = 0.12              # lidar: tỷ lệ mặt trước được phép có tia đi xuyên qua. Đo: đúng vật 0,
                                           # nhầm vật 0.17-0.53
    ambiguity_ratio: float = 0.9
    ambiguity_dist: float = 0.05
    ambiguity_yaw_deg: float = 3.0
    track_jump_xy: float = 0.25
    track_jump_yaw_deg: float = 15.0
    steady_yaw_deg: float = 3.0            # khung nhiễu khi đang bám: góc đổi quá mức này so với khung trước thì bỏ


@dataclass
class EstimatorParams:
    roi_min: tuple = (0.25, -1.5, 0.03)    # (x, y, z TRÊN SÀN) trong base_link; camera nằm sau tâm xe thì x tính
    roi_max: tuple = (3.5, 1.5, 2.0)       # từ camera, xem ``DockPoseEstimator.zone``
    floor_z: float = 0.0                   # độ cao sàn trong base frame
    voxel_size: float = 0.02
    min_points_per_voxel: int = 1
    min_scene_points: int = 50
    floor_leveling: bool = True
    floor_band: float = 0.15
    floor_ransac_thresh: float = 0.015
    floor_max_tilt_deg: float = 10.0
    floor_max_dz: float = 0.10
    floor_ema: float = 0.3
    floor_min_inliers: int = 200
    floor_update_every: int = 1            # cập nhật cân bằng sàn mỗi N khung
    nn_grid: bool = True                   # lưới tra cứu tương ứng (nhanh trên CPU yếu)
    nn_resolution: float = 0.01
    min_range: float = 0.0                 # cảm biến không đo được gần hơn mức này (m; lidar: 0.1-0.5)
    wide_view: bool = False                # lidar quét quá nửa vòng: chỗ không có điểm là trống, không phải mép ảnh
    up: tuple | None = None                # lidar: trục quay của nó trong base frame; góc cao thấp tính từ trục này
    search: SearchParams = field(default_factory=SearchParams)
    icp: IcpParams = field(default_factory=IcpParams)
    quality: QualityParams = field(default_factory=QualityParams)

    @classmethod
    def for_object(cls, template) -> "EstimatorParams":
        """Tham số hợp cỡ vật. Vật rộng hoặc cao từ 40 cm trở lên dùng đúng bộ mặc định (đo kỹ trên pallet);
        nhỏ hơn thì mọi kích thước lưới và khoảng dò co lại theo, nếu không vật chỉ còn vài chục điểm.

        ``template.meta["open_top"] = False``: vật không có gì ở trên, cao hơn mẫu là vật khác.
        """
        p, icp = cls(), IcpParams()
        if template.is_flat(p.roi_min[2]):
            p.search.top_k = 8                # tường và tủ quanh vật cũng cho điểm cao
        _, width, height = np.ptp(template.points, axis=0)
        k = min(1.0, max(width, height) / 0.40)
        p.voxel_size = max(0.008, k * p.voxel_size)
        volume = np.prod(np.ptp(template.points, axis=0) + 2 * max(icp.max_corr_dists) + 0.1)
        p.nn_resolution = max(0.004, k * p.nn_resolution, (volume / 3.5e6) ** (1 / 3))      # kệ cao: đỡ nặng
        p.roi_min = (*p.roi_min[:2], min(p.roi_min[2], max(0.012, 0.25 * height)))
        p.search.grid_res = max(0.012, k * p.search.grid_res)
        p.search.nms_dist, p.search.free_margin = k * p.search.nms_dist, k * p.search.free_margin
        icp.max_corr_dists = tuple(max(0.02, k * d) for d in icp.max_corr_dists)
        icp.crop_margin = k * icp.crop_margin
        icp.metric_margin = icp.side_margin = max(0.03, k * icp.side_margin)
        icp.coverage_radius = max(0.02, k * icp.coverage_radius)
        icp.obs_shift = k * icp.obs_shift
        # Xoay thử sao cho mép mặt trước dịch ~1 cm: 1.5° với pallet, nhiều hơn với vật hẹp.
        icp.obs_yaw = max(icp.obs_yaw, min(math.radians(8.0), 0.010 / (0.5 * width)))
        p.icp = icp
        p.quality.max_sigma_yaw_deg = max(p.quality.max_sigma_yaw_deg, min(4.0, 0.6 / width))
        if not template.meta.get("open_top", True):
            p.quality.max_extra_height = 0.05
        return p


@dataclass
class Detection:
    status: Status
    T_base_obj: np.ndarray | None = None
    cov_xyyaw: np.ndarray | None = None
    quality: dict = field(default_factory=dict)
    timings: dict = field(default_factory=dict)
    n_points: int = 0
    message: str = ""
    mode: str = ""
    floor: dict = field(default_factory=dict)


class DockPoseEstimator:
    def __init__(self, template, params: EstimatorParams | None = None):
        self.template = template
        self.params = p = params or EstimatorParams.for_object(template)
        z_cut = p.floor_z + p.roi_min[2]          # phần template dưới mức cắt sàn không thể thấy
        p.search.z_min = max(p.search.z_min, z_cut)
        p.icp.coverage_min_z = max(p.icp.coverage_min_z, z_cut)
        self.searcher = CorrelativeSearch(template, p.search)
        self.nn = template.nearest_grid(p.nn_resolution, max(p.icp.max_corr_dists) + 0.05) if p.nn_grid else None
        self._front = template.front_points(p.icp.coverage_min_z)
        self._only_front = template.planar or template.is_flat(p.icp.coverage_min_z)
        self.size = np.ptp(template.points, axis=0)      # (sâu, rộng, cao) của vật
        self._rng = np.random.default_rng(0)
        self.last_scene = self._cuts = self._misses = self._ends = None
        self.reset()

    def zone(self, camera_pos_base=None):
        """Hai góc (x, y, z) của vùng tìm vật, trong base_link.

        Xe nâng có bánh dưới càng thì tâm xe ở trước camera tới 0,9 m. Vùng lùi theo camera, nếu không vật mới tới
        ngang tâm xe đã bị bỏ, và xe phải đi mò theo bánh xe cả mét dù camera còn thấy rõ.
        """
        p, back = self.params, 0.0
        if camera_pos_base is not None:
            back = min(0.0, float(np.reshape(camera_pos_base, 3)[0]))
        return tuple((x + back, y, p.floor_z + z) for x, y, z in (p.roi_min, p.roi_max))

    def front_distance(self, camera_pos_base, T_base_obj) -> float:
        """Camera còn cách mặt trước vật bao xa, dọc hướng tiến vào (m; âm: đã qua mặt trước)."""
        return -float(transform_points(inv_T(T_base_obj), np.reshape(camera_pos_base, (1, 3)))[0, 0])

    def front_in_view(self, points_base, camera_pos_base, T_base_obj, min_visible: float = 0.6) -> bool:
        """Theo pose đang giữ, camera còn thấy đủ mặt trước vật để TÌM LẠI được không?

        Vào sát thì hàng khối gỗ đầu ra khỏi ảnh trước. Tìm lại lúc đó sẽ nhận hàng khối THỨ HAI làm
        mặt trước (pallet EUR: xa hơn đúng 0.53 m, mọi chỉ số chất lượng vẫn đẹp) và robot đi quá đích.
        Tầm nhìn suy từ chính cloud nên không cần nội tham số và đúng với mọi loại camera.
        """
        if self.front_distance(camera_pos_base, T_base_obj) >= max(self.size[0], self.size[1]):
            return True                           # còn xa: mất dấu là do bị che, cứ tìm lại
        F = transform_points(T_base_obj, self._front)
        P = finite_points(points_base)
        if not len(P) or not len(F):
            return False
        T_obj_base = inv_T(T_base_obj)
        cam = transform_points(T_obj_base, np.reshape(camera_pos_base, (1, 3)))[0]

        up = (0.0, 0.0, 1.0) if self.params.up is None else T_obj_base[:3, :3] @ np.asarray(self.params.up)

        def angles(A):                            # (ngang, đứng) nhìn từ camera, so với hướng tiến vào
            d = transform_points(T_obj_base, A) - cam
            rise = d @ up
            return np.c_[np.arctan2(d[:, 1], d[:, 0]),
                         np.arctan2(rise, np.sqrt(np.maximum((d * d).sum(axis=1) - rise * rise, 0.0)))]

        view, a = angles(P[:: max(1, len(P) // 5000)]), angles(F)
        lo, hi = view.min(axis=0), view.max(axis=0)
        inside = (a >= lo) & (a <= hi)
        seen = inside.all(axis=1) if hi[1] - lo[1] > 1e-3 else inside[:, 0]       # lidar 2D: mọi tia cùng độ cao
        seen &= np.linalg.norm(F - np.reshape(camera_pos_base, (1, 3)), axis=1) > self.params.min_range
        seen &= crop_box_mask(F, *self.zone(camera_pos_base))
        return float(seen.mean()) >= min_visible

    # ------------------------------------------------------------------ cân bằng sàn
    def reset(self) -> None:
        self._lev = np.zeros(3)          # (rx, ry, dz): phép quay nghiêng nhỏ nhất + dịch z
        self._lev_valid = self._lev_fresh = False
        self._frame = 0
        self._known = False              # vật đang bám đã từng đạt đủ mọi điều kiện

    @property
    def leveling_T(self) -> np.ndarray:
        return make_T(so3_exp((self._lev[0], self._lev[1], 0.0)), (0.0, 0.0, self._lev[2]))

    def floor_info(self) -> dict:
        tilt = math.degrees(float(np.linalg.norm(self._lev[:2])))
        return {"valid": self._lev_valid, "fresh": self._lev_fresh, "tilt_deg": tilt, "dz": float(self._lev[2])}

    def _update_leveling(self, P, lo, hi) -> bool:
        p = self.params
        m = ((np.abs(P[:, 2] - p.floor_z) < p.floor_band) & (P[:, 0] > lo[0]) & (P[:, 0] < hi[0])
             & (np.abs(P[:, 1]) < max(abs(lo[1]), abs(hi[1]))))
        band = P[m]
        if len(band) < p.floor_min_inliers:
            return False
        if len(band) > 4000:
            band = band[self._rng.choice(len(band), 4000, replace=False)]
        fit = fit_plane_ransac(band, p.floor_ransac_thresh, iterations=60, rng=self._rng)
        if fit is None or int(fit.inliers.sum()) < p.floor_min_inliers:
            return False
        n = fit.normal
        tilt = math.degrees(math.acos(min(1.0, max(-1.0, float(n[2])))))
        if tilt > p.floor_max_tilt_deg or abs(-fit.d - p.floor_z) > p.floor_max_dz:
            return False
        axis = np.cross(n, [0.0, 0.0, 1.0])
        s = float(np.linalg.norm(axis))
        rv = axis / s * math.atan2(s, float(n[2])) if s > 1e-12 else np.zeros(3)
        dz = leveling_transform(n, fit.d, p.floor_z)[2, 3]
        new = np.array([rv[0], rv[1], dz])
        a = p.floor_ema
        self._lev = new if not self._lev_valid else (1.0 - a) * self._lev + a * new
        self._lev_valid = True
        return True

    def preprocess(self, points_base, level: bool = True, camera_pos_base=None) -> np.ndarray:
        """Cân bằng sàn + cắt ROI (xóa sàn) + voxel. Trả (M,3) float64.

        ``level=False``: giữ cân bằng đã có (camera đã chui vào pallet thì "sàn" thấy được là ván đáy).
        """
        p = self.params
        P = finite_points(np.asarray(points_base, dtype=np.float32).reshape(-1, 3))
        self._dense = P[:0]
        if len(P) == 0:
            return np.zeros((0, 3))
        lo, hi = self.zone(camera_pos_base)
        if level and p.floor_leveling and self._frame % max(1, p.floor_update_every) == 0:
            self._lev_fresh = self._update_leveling(P, lo, hi)      # False: sàn không còn ở chỗ đã khai
        self._frame += 1
        if self._lev_valid:
            P = transform_points(self.leveling_T, P)
        self._dense = P[crop_box_mask(P, lo, hi)]
        Q, _ = voxel_downsample(self._dense, p.voxel_size, p.min_points_per_voxel)
        return Q.astype(np.float64)

    # ------------------------------------------------------------------ đánh giá
    def _judge(self, r, need_front: bool = True, known: bool = False, before=None):
        """``need_front=False``: đang bám ở cự ly mù, mặt trước vật đã ra khỏi ảnh. ``known``: lidar đang bám đúng vật
        đã từng đạt đủ điều kiện. Vào gần thì tia không còn chui vào hốc, khe hở với hàng kề nhìn xiên cũng không tách
        được nữa: những điều đã biết từ xa thì không hỏi lại. ``before``: pose khung trước của vật đang bám."""
        q = self.params.quality
        # Chỉ bỏ qua phần ngoài khung hình khi còn thấy mặt trước. Mặt trước đã ra khỏi ảnh thì vài mẩu còn sót
        # khớp vào đâu cũng đẹp, nên phải đòi thấy đủ cả vật.
        coverage = r.coverage if r.front >= q.min_front else r.coverage_all
        if coverage < q.min_coverage or r.inlier_ratio < q.min_inlier_ratio:
            return Status.LOW_QUALITY, (f"Khớp kém: coverage={coverage:.2f}, "
                                        f"inlier={r.inlier_ratio:.2f}")
        if r.blocked > q.max_blocked:
            return Status.BLOCKED, (f"Chỗ phải trống (hốc càng) bị chắn {100 * r.blocked:.0f}% — "
                                    "thùng đặc hoặc có vật trong hốc")
        if r.unknown_hole and not known:
            return Status.LOW_QUALITY, ("Quá ít tia lidar đi vào hốc nên không biết hốc có trống không — đứng cách "
                                        "vật 1 đến 2 m, gộp thêm vòng quét, hoặc đổi độ cao lidar")
        if need_front and r.pierced > q.max_pierced:
            return Status.LOW_QUALITY, (f"Tia lidar đi xuyên qua {100 * r.pierced:.0f}% chỗ đáng lẽ là mặt trước vật — "
                                        "vật khác, hoặc khai báo sai kích thước")
        if need_front and r.front < q.min_front:
            return Status.LOW_QUALITY, (f"Chỉ thấy {100 * r.front:.0f}% mặt trước vật — bị che, hoặc "
                                        "đang khớp nhầm vào vật khác")
        sizing = need_front and not known
        if sizing and r.extra_width > q.max_extra_width:
            return Status.LOW_QUALITY, (f"Mặt trước vật dài hơn mẫu {100 * r.extra_width:.0f} cm — sai "
                                        "mẫu (đo lại bề rộng vật), hoặc có vật khác áp sát")
        # Vị trí lấy từ hai mép (``edges``) thì bề rộng luôn phải đúng, nếu không đó là mép của vật bên cạnh.
        if abs(r.width_error) > q.max_extra_width and (r.edges or sizing):
            wide = np.ptp(self._front[:, 1])
            why = "có vật khác áp sát" if r.width_error > 0 else "bị che một bên, hoặc đứng quá gần"
            return Status.LOW_QUALITY, (f"Vật trước mặt rộng {100 * (wide + r.width_error):.0f} cm, khai báo "
                                        f"{100 * wide:.0f} cm — sai kích thước, hoặc {why}")
        if need_front and r.extra_height > q.max_extra_height:
            return Status.LOW_QUALITY, (f"Vật trước mặt cao hơn khai báo {100 * r.extra_height:.0f} cm — sai "
                                        "kích thước hoặc là vật khác")
        dz = float(r.T_base_obj[2, 3]) - self.params.floor_z
        if abs(dz) > q.max_dz:
            return Status.LOW_QUALITY, (f"Vật lệch khỏi mặt sàn {100 * dz:+.1f} cm: khớp nhầm vật khác, "
                                        "hoặc sai độ cao/góc camera (bật floor_leveling)")
        if r.rmse > q.max_rmse:
            return Status.LOW_QUALITY, f"RMSE lớn: {100 * r.rmse:.1f} cm"
        if r.degenerate and not self._steady(r, before):
            return Status.DEGENERATE, (f"Suy biến (observability={r.observability:.4f}): "
                                       "vật thiếu đặc trưng ngang/hướng")
        if r.sigma_xy > q.max_sigma_xy or r.sigma_yaw > math.radians(q.max_sigma_yaw_deg):
            return Status.LOW_QUALITY, (f"Bất định lớn: σxy={100 * r.sigma_xy:.1f} cm, "
                                        f"σyaw={math.degrees(r.sigma_yaw):.2f}°")
        return Status.OK, ""

    def _steady(self, r, before) -> bool:
        """Đang bám vật đã biết thì một phía xê dịch thử khớp tốt hơn chỉ là do nhiễu của khung này, miễn là tính cả hai
        phía vẫn rõ và góc không nhảy. Nhiễu kiểu D435 làm mất dấu 4% số khung vì chuyện này. Lúc TÌM thì không
        nới: đã có lần nhận pallet lệch ngang 32 cm.
        """
        if before is None or r.edges == 1 or r.observability_mean < self.params.icp.min_observability:
            return False
        return abs(pose2d(inv_T(before) @ r.T_base_obj)[2]) <= math.radians(self.params.quality.steady_yaw_deg)

    def _right_size(self, r) -> bool:
        """Thấy mặt trước vật, và nó không rộng/cao hơn khai báo (tường, tủ lớn cũng khớp được thùng nhỏ)."""
        q = self.params.quality
        return (r.front >= q.min_front and r.pierced <= q.max_pierced and r.extra_width <= q.max_extra_width
                and r.extra_height <= q.max_extra_height and abs(r.width_error) <= q.max_extra_width)

    def _part_of_another(self, r, results) -> bool:
        """Có chỗ đứng khác giải thích được các điểm của ``r`` VÀ nhiều điểm khác nữa.

        Xe đẩy sát camera: mặt bàn đã ra ngoài ảnh nên chỗ đứng đúng bị chấm coverage thấp, còn hai chân sau
        khớp đẹp vào hai chân trước của mẫu. ``r`` khi đó chỉ là một phần của vật đứng gần hơn.
        """
        n = int(r.matched.sum())
        return any(o is not r and o.inlier_ratio >= self.params.quality.min_inlier_ratio
                   and o.matched.sum() > 1.2 * n and (o.matched & r.matched).sum() > 0.7 * n
                   and self._distinct(o.T_base_obj, r.T_base_obj) for o in results)

    def _deck_cut_by_view(self, r, cam, points_base, camera_pos_base) -> bool:
        """Camera nhìn từ trên xuống vật thấp mà ngay trước mép trước (5 cm) đã ra ngoài khung hình: không biết đó là
        mép trước thật hay là chỗ mặt trên bị khung hình cắt ngang. Pallet ở ngay dưới camera thì báo xa hơn 25-45 cm.
        Mép dưới khung hình suy từ chính đám mây điểm (theo từng 3° ngang), nên node ROS cũng dùng được."""
        top = self._front[self._front[:, 2] > self._front[:, 2].max(initial=0.0) - 0.02]
        P = finite_points(points_base)
        P = P[:: max(1, len(P) // 50_000)]

        def look(Q, eye):                         # (ô 3° ngang, độ dốc nhìn xuống) từ camera
            x, y, z = (np.asarray(Q, dtype=float) - np.reshape(eye, (1, 3))).T
            return (np.degrees(np.arctan2(y, x)) // 3).astype(int) % 120, -z / np.maximum(np.hypot(x, y), 1e-6)

        lowest = np.full(120, -np.inf)
        np.maximum.at(lowest, *look(P, camera_pos_base))
        way, slope = look(transform_points(r.T_base_obj, top - (0.05, 0.0, 0.0)), cam)
        known = np.isfinite(lowest[way])
        way, slope = way[known], slope[known]
        return len(way) > 0 and slope.min() > 0.0 and float(np.mean(slope > lowest[way])) > 0.5

    def _one_row_off(self, r, eye, ends, wary: bool = False) -> bool:
        """Dời vật đi đúng một hàng chân thì không tia nào phản đối, mà cũng không gì chỉ hợp với chỗ này.

        Vừa bật lên thì xe đẩy đã ở sát, hoặc robot đang nằm trong lòng nó: chân trước ngoài tầm nhìn, hai chân sau khớp
        vào mẫu đẹp y như hai chân trước, nên xe đẩy bị báo ở xa hơn thật đúng 85 cm. Chỉ thấy một chân thì lệch ngang
        cũng nhầm như vậy. ``eye``: chỗ đặt cảm biến; ``ends``: tia đi sát từng điểm dừng ở đâu (``RayView.ends``).
        ``wary``: camera vừa ở sát vật rồi mất dấu, có thể đã vào hẳn bên trong. Khi đó phải thấy rõ đây là hàng đầu:
        các tia đi xuyên qua vật nếu vật ở gần hơn một hàng, hoặc dừng nhiều ở phần mà chỉ chỗ này mới có.
        """
        S, moves, only_here, only_there = self.template.rows(self.params.icp.coverage_min_z)
        if not len(moves):
            return False
        T_obj_base, front = inv_T(r.T_base_obj), S[:, 0] < S[:, 0].min() + 0.03
        seen = transform_points(T_obj_base, self.last_scene[r.matched])
        eye = transform_points(T_obj_base, np.reshape(eye, (1, 3)))[0]
        stop, through = ray_stops(S, ends, r.T_base_obj)
        if through.sum() > max(8, 0.15 * (stop | through).sum()):
            return True                                  # nhìn xuyên qua chỗ đáng lẽ là chân sau (đúng chỗ: dưới 5%)
        for d, here, there in zip(moves, only_here, only_there):
            if wary and d[0] > 0.0:
                s, t = ray_stops(S, ends, r.T_base_obj @ make_T(np.eye(3), -d))
                if (t.sum() > max(8, 0.25 * (s | t).sum()) or t[front].sum() > max(8, s[front].sum())
                        or stop[here].sum() > max(0.25 * stop.sum(), 10 * through[here].sum())):
                    continue
                return True
            if stop[here].sum() > max(4, through[here].sum()):
                continue                                 # có tia dừng ở phần chỉ chỗ này mới có
            x, *yz = eye + d
            if x > 0.0 and np.abs(S[front, 1:] - yz).max(axis=1).min() < 0.03:
                continue                                 # chỗ kia thì robot đang ở trong lòng vật, sau một mặt đặc
            s, t = ray_stops(S, ends, r.T_base_obj @ make_T(np.eye(3), -d))
            if t.sum() > max(4, 0.25 * (s | t).sum()) or t[front].sum() > max(8, s[front].sum()):
                continue                                 # tia đi xuyên qua vật nếu vật ở chỗ kia
            if s[there].sum() <= 4 and np.mean(self.template.kdtree().query(seen + d)[0] > 0.03) > 0.1:
                continue                                 # vách xiên, hông vật chỉ khớp ở chỗ này
            return True
        return False

    def _distinct(self, Ta, Tb) -> bool:
        q = self.params.quality
        xa, ya, ta = pose2d(Ta)
        xb, yb, tb = pose2d(Tb)
        return (math.hypot(xa - xb, ya - yb) > q.ambiguity_dist
                or abs(math.degrees(wrap_angle(ta - tb))) > q.ambiguity_yaw_deg)

    def _jump(self, T, T0) -> bool:
        q = self.params.quality
        x, y, t = pose2d(T)
        x0, y0, t0 = pose2d(T0)
        return (math.hypot(x - x0, y - y0) > q.track_jump_xy
                or abs(math.degrees(wrap_angle(t - t0))) > q.track_jump_yaw_deg)

    @staticmethod
    def _quality_dict(r) -> dict:
        return {"coverage": r.coverage, "inlier_ratio": r.inlier_ratio, "rmse": r.rmse,
                "sigma_xy": r.sigma_xy, "sigma_yaw_deg": math.degrees(r.sigma_yaw),
                "observability": r.observability, "blocked": r.blocked, "front": r.front,
                "extra_width": r.extra_width, "extra_height": r.extra_height, "edges": r.edges, "pierced": r.pierced,
                "score": r.score, "iterations": r.iterations}

    def _icp(self, S, T0, cam):
        return icp_point_to_plane(S, self.template, T0, self.params.icp, nn=self.nn,
                                  camera_pos_base=cam, dense=self._dense, cuts=self._cuts, misses=self._misses,
                                  ends=self._ends)

    # ------------------------------------------------------------------ xử lý 1 khung
    def process(self, points_base, camera_pos_base=None, prior_T_base_obj=None, search: bool = True, view=None,
                wary: bool = False, R_base_optical=None) -> Detection:
        """``search=False``: chỉ bám quanh ``prior``, không tìm lại (xem ``front_in_view``). ``wary``: vừa mất dấu khi
        camera ở sát vật và không biết robot đã đi tiếp bao xa (xem ``_one_row_off``).

        ``view`` (``DepthFrame.view``): biết giới hạn khung hình thì vật cao đứng gần, đỉnh ở ngoài ảnh, vẫn đo được.
        Lidar (``LidarFrame.view``) còn cho biết từng tia dừng ở đâu. ``R_base_optical``: hướng camera, dùng khi không có
        ``view``; không biết thì mép vật rơi vào dải mù của camera stereo vẫn bị tưởng là mép thật (``SideLimits``).
        """
        p = self.params
        tm = {}
        t0 = time.perf_counter()
        S = self.preprocess(points_base, level=search, camera_pos_base=camera_pos_base)
        level, unlevel = self.leveling_T, inv_T(self.leveling_T)
        lidar = hasattr(view, "ends")

        def stops(rays):
            return lambda P: transform_points(level, rays.ends(transform_points(unlevel, P)))

        if self.template.planar:                  # lidar 2D quét kín cả hàng: đếm điểm là đủ
            self._ends = self._misses = None
        else:
            self._ends = stops(view) if lidar else None
            self._misses = view and (lambda P: view.misses(transform_points(unlevel, P)))
        self.last_scene = S                       # để node phát debug ~/roi_cloud
        tm["preprocess"] = 1000 * (time.perf_counter() - t0)
        det = Detection(Status.NO_POINTS, n_points=len(S), timings=tm, floor=self.floor_info())

        def done(d):
            tm["total"] = 1000 * (time.perf_counter() - t0)
            return d

        if len(S) < p.min_scene_points:
            det.message = f"Quá ít điểm trong ROI ({len(S)})"
            return done(det)
        cam = None
        if camera_pos_base is not None:
            cam = np.asarray(camera_pos_base, dtype=float)
            if self._lev_valid:
                cam = transform_points(self.leveling_T, cam.reshape(1, 3))[0]
            if p.wide_view:
                self._cuts = None
            else:
                if view is not None and not lidar:
                    R_base_optical = view.T_base_optical[:3, :3]
                sides = SideLimits(points_base, camera_pos_base, R_base_optical)
                self._cuts = lambda *ends: sides.cuts(*(transform_points(unlevel, E) for E in ends))

        # --- 1) chế độ bám: ICP từ pose dự đoán
        lidar, T0 = lidar or self.template.planar, None
        self._known = self._known and prior_T_base_obj is not None
        if (prior_T_base_obj is not None and lidar and self._only_front
                and not self.front_in_view(points_base, camera_pos_base, prior_T_base_obj)):
            # Cả vật chỉ có mặt trước để nhìn mà mặt đó đã gần hơn cự ly lidar đo được: điểm còn lại là của vòng quét
            # cũ và của hàng kề bên, khớp vẫn đẹp nhưng lệch tới 8 cm.
            search = False
        elif prior_T_base_obj is not None:
            Tp = np.asarray(prior_T_base_obj, dtype=float)
            if self._lev_valid:
                Tp = self.leveling_T @ Tp
            x, y, yaw = pose2d(Tp)
            T0 = T_from_xyz_yaw(x, y, p.floor_z, yaw)
            t1 = time.perf_counter()
            r = self._icp(S, T0, cam)
            tm["icp"] = 1000 * (time.perf_counter() - t1)
            status, msg = self._judge(r, need_front=search, known=self._known and lidar,
                                      before=T0 if self._known else None)
            # Suy biến: vật đang bám vẫn ở đó, chỉ là chưa đủ mép để tính chính xác. Tìm lại lúc này thì chỗ đúng bị loại
            # vì suy biến, còn thùng y hệt ở phía sau hay một chỗ khớp lệch 5° lại được nhận.
            still = status == Status.DEGENERATE and self._known and search
            if (status == Status.OK or still) and not self._jump(r.T_base_obj, T0):
                self._known = True
                return done(Detection(status, r.T_base_obj, r.cov_xyyaw, self._quality_dict(r),
                                      tm, len(S), msg, "track", self.floor_info()))
            # bám thất bại / nhảy cóc -> tìm kiếm lại toàn cục ngay trong khung này
        if not search:
            det.status, det.mode = Status.BLIND, "track"
            det.message = "Quá gần, mặt trước vật ra khỏi tầm nhìn — giữ pose cũ"
            return done(det)

        # --- 2) chế độ tìm kiếm toàn cục (có thể gặp vật khác nên luôn đòi thấy hốc trống)
        t1 = time.perf_counter()
        lo, hi = self.zone(camera_pos_base)
        hyps = self.searcher.search(S, lo[:2], hi[:2])
        tm["search"] = 1000 * (time.perf_counter() - t1)
        det.mode = "search"
        if not hyps:
            det.status, det.message = Status.NOT_FOUND, "Không tìm thấy vật trong ROI"
            return done(det)
        t1 = time.perf_counter()
        starts = [T_from_xyz_yaw(h.x, h.y, p.floor_z, h.yaw) for h in hyps]
        if self._ends is not None and len(starts) > 5:
            # Tường hai bên có nhiều điểm hơn vật nên chiếm gần hết các chỗ điểm cao. Hỏi các tia trước khi khớp ICP.
            # Ba chỗ điểm cao nhất luôn được xét: lưới tìm lệch 3 cm là các tia đã trượt khỏi chân xe rộng 5 cm.
            order = np.argsort(-front_support(self.template, starts, self._ends, p.icp.coverage_min_z), kind="stable")
            starts = [starts[k] for k in dict.fromkeys([0, 1, 2, *order[:5]])]
        results = [self._icp(S, T, cam) for T in starts]
        tm["icp"] = 1000 * (time.perf_counter() - t1)
        # ICP có thể xoay template ra ngoài góc quét (khớp nhầm hông vật vào mặt khác): robot không
        # thể tiến vào từ hướng đó nên bỏ luôn.
        lim = math.radians(p.search.yaw_range_deg + p.search.yaw_step_deg)
        results = [r for r in results if abs(pose2d(r.T_base_obj)[2]) <= lim]
        if not results:
            det.status, det.message = Status.NOT_FOUND, "Không có ứng viên nào quay mặt về robot"
            return done(det)
        # Ứng viên thấy được mặt trước và đúng cỡ luôn được xét trước.
        results.sort(key=lambda r: (self._right_size(r), r.score), reverse=True)
        # Ứng viên có hốc bị chắn không phải vật cần tìm (vd. thùng hàng bên cạnh): bỏ qua để
        # không che mất vật thật; nếu không còn ứng viên nào đạt thì báo BLOCKED.
        top = results[0]
        results = [r for r in results if r.blocked <= p.quality.max_blocked] or [top]
        best = results[0]
        status, msg = self._judge(best)
        if status != Status.OK and top.blocked > p.quality.max_blocked:
            best = top
            status, msg = self._judge(top)
        if status == Status.OK and self._part_of_another(best, results):
            status, msg = Status.LOW_QUALITY, "Chỉ thấy một phần vật vì đứng quá gần — lùi ra"
        # Lần đầu nhìn thấy (hoặc tìm lại được ở chỗ khác hẳn chỗ đã biết) thì hỏi thêm các tia.
        new = not self._known or T0 is None or self._distinct(best.T_base_obj, T0)
        if status == Status.OK and cam is not None and new:
            away = np.linalg.norm(transform_points(best.T_base_obj, self._front) - cam, axis=1)
            if lidar and self._only_front and np.mean(away < p.min_range) > 0.1:   # giữa mặt vật không có điểm nào
                status, msg = Status.LOW_QUALITY, "Mặt trước vật gần hơn cự ly lidar đo được — lùi ra"
            elif not lidar and self._deck_cut_by_view(best, cam, points_base, camera_pos_base):
                status, msg = Status.LOW_QUALITY, "Mép trước vật nằm ngay mép dưới khung hình — lùi ra"
            elif self._one_row_off(best, cam, stops(view if hasattr(view, "ends") else
                                                    RayView.of(points_base, camera_pos_base)), wary):
                status, msg = Status.LOW_QUALITY, ("Chỉ thấy một phần vật, chưa biết là chân trước hay chân sau — "
                                                   "lùi ra, hoặc dọn vật che")
        det = Detection(status, best.T_base_obj, best.cov_xyyaw, self._quality_dict(best), tm,
                        len(S), msg, "search", self.floor_info())
        if status != Status.OK:
            return done(det)
        q = p.quality
        for r in results[1:]:
            if (self._judge(r)[0] == Status.OK and r.score >= q.ambiguity_ratio * best.score
                    and self._distinct(r.T_base_obj, best.T_base_obj)):
                x, y, yaw = pose2d(r.T_base_obj)
                det.status = Status.AMBIGUOUS
                det.message = (f"Mơ hồ: có vật thứ hai giống (x={x:.2f}, y={y:.2f}, "
                               f"yaw={math.degrees(yaw):.1f}°) — thu hẹp ROI hoặc dùng pose kỳ vọng")
                break
        self._known = self._known or det.status == Status.OK
        return done(det)
