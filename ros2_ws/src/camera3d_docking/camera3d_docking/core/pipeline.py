"""Toàn bộ chuỗi xử lý cho robot KHÔNG chạy ROS: khung depth -> tọa độ cho PID và navigation.

    pipe = DockingPipeline(Template.load("euro_pallet.npz"), Mount.load("mount.json"))
    pipe.update(frame, odom)              # mỗi khung camera (10-30 Hz)
    fix = pipe.coordinates(odom, now)     # mỗi chu kỳ điều khiển (20-50 Hz)
    fix.error                             # (quãng còn lại, lệch ngang, lệch góc) -> PID
    fix.staging                           # điểm đứng trước vật -> đích cho navigation

``odom`` = (x, y, yaw) của robot trong frame cố định (odom hoặc map). Không có odometry thì bỏ trống:
vẫn ra tọa độ theo từng khung, nhưng không lọc Kalman và không giữ được pose khi vào vùng mù.

``coordinates`` trả None khi không còn tọa độ đáng tin -> robot phải dừng.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .calibration import Mount
from .cloud import finite_points
from .control import PathError, path_error
from .estimator import Detection, DockPoseEstimator, EstimatorParams, Status
from .geometry import T_from_xyz_yaw, inv_T, pose2d, transform_points, wrap_angle
from .kalman import StaticPoseKF


NO_ODOM_HOLD = 0.3      # s; không odometry thì pose cũ hết giá trị rất nhanh vì robot vẫn đang đi


class OdomBuffer:
    """Nhớ odometry vài giây gần nhất để hỏi lại "lúc CHỤP khung này robot ở đâu".

    Camera trễ ~0.1 s: đang quay 0.5 rad/s mà ghép khung với odometry hiện tại thì sai 3°.
    """

    def __init__(self, seconds: float = 3.0):
        self.seconds = seconds
        self.items = deque()

    def add(self, stamp: float, x: float, y: float, yaw: float) -> None:
        if self.items and stamp <= self.items[-1][0]:
            return
        self.items.append((stamp, x, y, yaw))
        while self.items[0][0] < stamp - self.seconds:
            self.items.popleft()

    def at(self, stamp: float, max_gap: float = 0.3):
        """(x, y, yaw) nội suy tại ``stamp``; None nếu odometry thiếu hoặc cách quá ``max_gap`` giây."""
        if not self.items:
            return None
        new = self.items[-1]
        if stamp >= new[0]:
            return new[1:] if stamp - new[0] <= max_gap else None
        for old in reversed(self.items):
            if old[0] <= stamp:
                a = (stamp - old[0]) / (new[0] - old[0])
                return (old[1] + a * (new[1] - old[1]), old[2] + a * (new[2] - old[2]),
                        wrap_angle(old[3] + a * wrap_angle(new[3] - old[3])))
            new = old
        return new[1:] if new[0] - stamp <= max_gap else None


@dataclass
class DockFix:
    """Tọa độ tại một thời điểm. Mọi pose là (x, y, yaw) m, rad."""
    age: float                       # tuổi của phép đo gần nhất (s)
    object: tuple                    # tâm mặt trước vật trong base_link
    goal: tuple                      # nơi base_link phải dừng, trong base_link
    error: PathError                 # sai số so với đường vào -> PID
    staging: tuple                   # điểm đứng trước vật, trong base_link
    object_fixed: tuple | None = None    # như trên nhưng trong odom/map (khi có odometry)
    goal_fixed: tuple | None = None
    staging_fixed: tuple | None = None   # -> đích của Nav2 / bộ dẫn đường
    distance: float = 0.0            # robot tới vật (m)
    blind: bool = False              # đã sát vật, đang đi bằng odometry (bình thường, chưa mất dấu)

    @property
    def detection_age(self) -> float:
        """Tuổi để đưa vào ``DockingFSM.step``: mù có chủ đích thì không tính là mất dấu."""
        return 0.0 if self.blind else self.age


class DockingPipeline:
    def __init__(self, template, mount: Mount, goal=(-0.35, 0.0, 0.0), staging: float = 1.6,
                 backward: bool = False, params: EstimatorParams | None = None,
                 kf: StaticPoseKF | None = None, r_min=(0.005, 0.005, math.radians(0.3)),
                 hold: float = 1.0, rear: bool | None = None):
        """``goal``: (x, y, yaw) của base_link trong frame vật khi đã dock (gốc = tâm mặt trước, +x vào
        trong). ``staging``: điểm chuẩn bị cách mặt vật bao xa (m). ``backward``: lùi vào.
        ``hold``: mất dấu quá lâu (s) mà không phải do vào vùng mù thì thôi trả tọa độ.
        ``rear``: tìm vật ở phía sau xe; bỏ trống: theo hướng nhìn của camera."""
        self.estimator = DockPoseEstimator(template, params)
        self.hold = hold
        self.T_base_opt = mount.T_base_optical()
        # Nhìn ra sau: chạy estimator trong frame quay 180° để vật vẫn ở "phía trước".
        if rear is None:
            rear = math.cos(math.radians(mount.yaw_deg)) < 0.0
        self.T_base_est = T_from_xyz_yaw(0.0, 0.0, 0.0, math.pi if rear else 0.0)
        self.T_est_opt = inv_T(self.T_base_est) @ self.T_base_opt
        turn = math.pi if backward else 0.0
        self.backward = backward
        self.T_obj_goal = T_from_xyz_yaw(goal[0], goal[1], 0.0, goal[2] + turn)
        self.T_obj_staging = T_from_xyz_yaw(-staging, goal[1], 0.0, goal[2] + turn)
        self.kf = kf or StaticPoseKF()
        self.R_min = np.diag(np.square(r_min))
        self.reset()

    def reset(self) -> None:
        self.estimator.reset()
        self.kf.reset()
        self._T_base_obj = None          # phép đo gần nhất, dùng khi không có odometry
        self._stamp = self._now = None
        self._blind = False
        self._min_front = 0.0            # không odometry: chỉ nhận lại vật ở xa hơn mức này

    def update(self, frame, odom=None, stride: int = 1) -> Detection:
        """Xử lý một ``DepthFrame``; ``odom`` là pose robot LÚC CHỤP khung đó."""
        P = transform_points(self.T_est_opt, finite_points(frame.cloud(stride).reshape(-1, 3)))
        cam = self.T_est_opt[:3, 3]
        self._now, self._blind = frame.stamp, False
        prior = None
        if odom is not None and self.kf.initialized:
            prior = inv_T(T_from_xyz_yaw(odom[0], odom[1], 0.0, odom[2])) @ self._T_fixed_obj()
        elif odom is None:
            prior = self._T_base_obj
        if prior is not None:
            prior = inv_T(self.T_base_est) @ prior
            if odom is None:       # pose cũ không dịch theo robot -> đã gần vật thì chỉ dám bám
                self._blind = self.estimator.front_distance(cam, prior) < self.estimator.size[:2].max()
            else:
                self._blind = not self.estimator.front_in_view(P, cam, prior)
        det = self.estimator.process(P, cam, prior, search=not self._blind, view=frame.view(self.T_est_opt))
        if odom is None:
            return self._without_odometry(det, cam, prior, frame.stamp)
        if det.status != Status.OK:
            return det
        T_fixed_est = T_from_xyz_yaw(odom[0], odom[1], 0.0, odom[2]) @ self.T_base_est
        J = T_fixed_est[:3, :3]
        z = pose2d(T_fixed_est @ det.T_base_obj)
        if self.kf.update(z, J @ det.cov_xyyaw @ J.T + self.R_min, frame.stamp):
            self._stamp = frame.stamp
        return det

    def _without_odometry(self, det, cam, prior, stamp) -> Detection:
        """Không biết robot đã đi bao xa, nên mất dấu ở gần thì vật tìm lại được có thể chỉ là hàng
        khối phía sau: bắt robot lùi ra đủ xa rồi mới tin."""
        est = self.estimator
        if det.status == Status.OK:
            if est.front_distance(cam, det.T_base_obj) >= self._min_front:
                x, y, yaw = pose2d(self.T_base_est @ det.T_base_obj)
                self._T_base_obj, self._stamp = T_from_xyz_yaw(x, y, 0.0, yaw), stamp
                self._min_front = 0.0
                return det
            det.status = Status.BLIND
            det.message = f"Mất dấu khi đã sát vật — lùi ra xa hơn {self._min_front:.1f} m để tìm lại"
        elif prior is not None and stamp - self._stamp > min(self.hold, NO_ODOM_HOLD):
            self._T_base_obj = None              # thôi bám, khung sau tìm lại từ đầu
            if self._blind:                      # cấu trúc bên trong vật luôn gần hơn mức này
                self._min_front = max(est.front_distance(cam, prior), 0.0) + float(est.size[0])
        return det

    def _T_fixed_obj(self):
        x, y, yaw = self.kf.x
        return T_from_xyz_yaw(x, y, 0.0, yaw)

    def coordinates(self, odom=None, now: float | None = None) -> DockFix | None:
        """Tọa độ hiện tại (``now``: mặc định là lúc chụp khung cuối). None: chưa thấy vật, hoặc mất
        dấu quá ``hold`` giây. Vào vùng mù thì odometry giữ được pose, nên không giới hạn thời gian."""
        if self._stamp is None:
            return None
        age = max(0.0, (self._now if now is None else now) - self._stamp)
        if odom is None and age > min(self.hold, NO_ODOM_HOLD):
            return None
        if odom is not None and age > self.hold and not self._blind:
            return None
        T_fb = None
        if odom is not None:
            if not self.kf.initialized:
                return None
            T_fb = T_from_xyz_yaw(odom[0], odom[1], 0.0, odom[2])
            T_bo = inv_T(T_fb) @ self._T_fixed_obj()
        else:
            T_bo = self._T_base_obj
            if T_bo is None:
                return None
        goal, staging = T_bo @ self.T_obj_goal, T_bo @ self.T_obj_staging
        fix = DockFix(age=age, object=pose2d(T_bo), goal=pose2d(goal),
                      error=path_error(*pose2d(goal), backward=self.backward), staging=pose2d(staging),
                      distance=math.hypot(T_bo[0, 3], T_bo[1, 3]),
                      blind=bool(self._blind) and odom is not None)
        if T_fb is not None:
            fix.object_fixed, fix.goal_fixed, fix.staging_fixed = (
                pose2d(T_fb @ T) for T in (T_bo, goal, staging))
        return fix
