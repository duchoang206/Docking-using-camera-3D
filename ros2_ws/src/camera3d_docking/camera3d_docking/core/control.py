"""Điều khiển docking: luật điều khiển mượt Park & Kuipers (2011) + máy trạng thái.

Luật giống nav2_graceful_controller / opennav_docking (cùng tham số mặc định), viết lại
bằng Python cho robot KHÔNG chạy Nav2. Đích (x, y, ψ) tính trong frame robot.
    α = atan2(y, x);  φ = wrap(ψ − α);  δ = wrap(−α);  r = √(x²+y²)
    κ = −(1/r)·[k_δ(δ − atan(−k_φ φ)) + (1 + k_φ/(1+(k_φ φ)²)) sin δ]
    v = v_max / (1 + β|κ|^λ) (giảm khi r < slowdown_radius);  ω = κ·v
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import NamedTuple


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class ControlLawParams:
    k_phi: float = 3.0
    k_delta: float = 2.0
    beta: float = 0.4
    lam: float = 2.0
    v_max: float = 0.25
    v_min: float = 0.02
    w_max: float = 0.75
    slowdown_radius: float = 0.25


def smooth_control(x: float, y: float, yaw: float, p: ControlLawParams, backward: bool = False):
    """(v, ω) đưa robot tới đích (x, y, yaw) trong frame robot. backward: lùi vào đích."""
    if backward:  # robot "ảo" quay 180°: đích trong frame ảo = (−x, −y, yaw)
        v, w = smooth_control(-x, -y, yaw, p, backward=False)
        return -v, w
    r = math.hypot(x, y)
    if r < 1e-6:
        return 0.0, 0.0
    alpha = math.atan2(y, x)
    phi = _wrap(yaw - alpha)
    delta = _wrap(-alpha)
    kappa = -(1.0 / r) * (p.k_delta * (delta - math.atan(-p.k_phi * phi))
                          + (1.0 + p.k_phi / (1.0 + (p.k_phi * phi) ** 2)) * math.sin(delta))
    v = p.v_max / (1.0 + p.beta * abs(kappa) ** p.lam)
    v = min(v, p.v_max * r / p.slowdown_radius)
    v = min(max(v, p.v_min), p.v_max)
    if abs(kappa * v) > p.w_max:  # giữ nguyên độ cong khi bão hòa vận tốc góc
        v = p.w_max / abs(kappa)
    return v, kappa * v


class PathError(NamedTuple):
    """Sai số của robot so với ĐƯỜNG VÀO (trục x của đích)."""
    remaining: float      # quãng còn lại dọc đường vào (m, > 0 khi chưa tới)
    lateral: float        # robot lệch sang TRÁI đường vào (m)
    heading: float        # robot quay TRÁI so với hướng đích (rad)


def path_error(x: float, y: float, yaw: float, backward: bool = False) -> PathError:
    """Sai số từ đích (x, y, yaw) đo trong frame robot (base_link)."""
    c, s = math.cos(yaw), math.sin(yaw)
    ahead = c * x + s * y
    return PathError(-ahead if backward else ahead, s * x - c * y, _wrap(-yaw))


class DockState(str, Enum):
    IDLE = "IDLE"
    WAIT_DETECTION = "WAIT_DETECTION"
    APPROACH = "APPROACH"
    BLIND = "BLIND"
    DOCKED = "DOCKED"
    RETREAT = "RETREAT"
    FAILED = "FAILED"


@dataclass
class FsmParams:
    goal_tol_x: float = 0.01          # dừng khi còn < 1 cm dọc trục dock
    blind_zone: float = 0.6           # < 0.6 m tới đích: không cần phát hiện mới (vùng mù)
    blind_speed: float = 0.08         # tốc độ tối đa trong vùng mù (m/s)
    detection_timeout: float = 5.0    # chờ phát hiện ban đầu (s)
    lost_timeout: float = 1.0         # mất dấu ngoài vùng mù quá lâu -> lùi lại thử lại
    approach_timeout: float = 60.0
    max_retries: int = 2
    retreat_distance: float = 0.5
    retreat_speed: float = 0.1
    acc_v: float = 0.5                # giới hạn gia tốc (m/s²)
    acc_w: float = 1.5                # (rad/s²)
    backward: bool = False            # lùi vào (xe nâng càng phía sau)
    # Còn cách đích align_at (m) mà chưa thẳng hàng thì lùi ra thử lại, không đâm vào khối pallet.
    # Đặt = độ sâu càng vào hốc + 0.1 (0: không kiểm tra). PID cần ~1 m để thẳng hàng, nên điểm xuất
    # phát phải cách đích >= align_at + 1.0 và retreat_distance >= 0.8.
    align_at: float = 0.0
    align_tol_y: float = 0.03
    align_tol_yaw_deg: float = 2.0
    turn_clear: float = 0.3           # lùi ra xa hơn align_at chừng này (m) thì mũi xe hết vướng vật, xoay được


class DockingFSM:
    """IDLE → WAIT_DETECTION → APPROACH → BLIND → DOCKED  (lỗi: RETREAT → thử lại | FAILED)."""

    def __init__(self, law: ControlLawParams | None = None, params: FsmParams | None = None,
                 controller=None):
        """``controller(x, y, yaw, dt) -> (v, ω)`` thay luật Park–Kuipers, vd. core.pid.PidController."""
        self.law = law or ControlLawParams()
        self.p = params or FsmParams()
        self.controller = controller
        self.state = DockState.IDLE
        self.message = ""
        self.retries = 0
        self._v = self._w = 0.0
        self._t_state = self._t_start = self._t_last = 0.0
        self._retreated = 0.0
        self._aligned = False

    # ------------------------------------------------------------------ điều khiển vòng ngoài
    def start(self, now: float) -> None:
        self.retries = 0
        self._t_start = now
        self._set(DockState.WAIT_DETECTION, now, "Đang chờ phát hiện vật")
        self._v = self._w = 0.0
        self._t_last = now

    def cancel(self) -> None:
        self.state = DockState.IDLE
        self.message = "Đã hủy"
        self._v = self._w = 0.0

    def _set(self, state: DockState, now: float, msg: str = "") -> None:
        self.state = state
        self._t_state = now
        self.message = msg

    def _remaining(self, tgt) -> float:
        """Quãng còn lại dọc trục đích (dương = chưa tới)."""
        return path_error(*tgt, backward=self.p.backward).remaining

    def _limit(self, v: float, w: float, dt: float):
        dv = self.p.acc_v * dt
        dw = self.p.acc_w * dt
        self._v = min(max(v, self._v - dv), self._v + dv)
        self._w = min(max(w, self._w - dw), self._w + dw)
        return self._v, self._w

    def _straighten(self, target) -> float:
        """ω để vừa lùi vừa xoay về thẳng đường vào: đang xiên mà lùi thẳng thì càng lùi càng lệch. 0 khi mũi xe còn sát
        vật hoặc còn ở trong (xoay là quét vào nó), khi không biết điều đó, và khi không biết vật ở đâu."""
        p = self.p
        if target is None or p.align_at <= 0.0 or self._remaining(target) < p.align_at + p.turn_clear:
            return 0.0
        return min(max(-2.0 * path_error(*target, backward=p.backward).heading, -0.3), 0.3)

    def _fail_or_retry(self, now: float, reason: str) -> None:
        if self.retries < self.p.max_retries:
            self._retreated = 0.0
            self._set(DockState.RETREAT, now, f"{reason} — lùi lại thử lần {self.retries + 1}")
        else:
            self._set(DockState.FAILED, now, f"{reason} — đã hết số lần thử")

    def step(self, now: float, target_base, detection_age, contact: bool = False):
        """Một chu kỳ điều khiển -> (v, ω). target_base: đích cuối (x,y,yaw) trong base hoặc None."""
        dt = max(0.0, now - self._t_last)
        self._t_last = now
        s, p = self.state, self.p
        if s in (DockState.IDLE, DockState.DOCKED, DockState.FAILED):
            self._v = self._w = 0.0
            return 0.0, 0.0
        if contact and s in (DockState.APPROACH, DockState.BLIND):
            self._set(DockState.DOCKED, now, "Tiếp xúc — đã dock")
            self._v = self._w = 0.0
            return 0.0, 0.0
        if now - self._t_start > p.approach_timeout:
            self._set(DockState.FAILED, now, "Quá thời gian docking")
            self._v = self._w = 0.0
            return 0.0, 0.0
        fresh = detection_age is not None and detection_age < p.lost_timeout

        if s == DockState.WAIT_DETECTION:
            if target_base is not None and fresh:
                self._set(DockState.APPROACH, now, "Đang tiếp cận")
                self._aligned = False
                if self.controller is not None:
                    self.controller.reset()
            elif now - self._t_state > p.detection_timeout:
                self._set(DockState.FAILED, now, "Không phát hiện được vật")
            self._v = self._w = 0.0
            return 0.0, 0.0

        if s == DockState.RETREAT:
            sign = 1.0 if p.backward else -1.0   # đi ngược hướng tiếp cận
            # chỉ tính phần đi THEO hướng lùi (lúc đầu còn trôi tới do giới hạn gia tốc)
            self._retreated += max(0.0, sign * self._v) * dt
            if self._retreated >= p.retreat_distance:
                self.retries += 1
                self._set(DockState.WAIT_DETECTION, now, "Thử tiếp cận lại")
                self._v = self._w = 0.0
                return 0.0, 0.0
            return self._limit(sign * p.retreat_speed, self._straighten(target_base), dt)

        # APPROACH / BLIND
        if target_base is None:
            self._fail_or_retry(now, "Mất pose đích")
            return self._limit(0.0, 0.0, dt)
        remaining = self._remaining(target_base)
        if remaining <= p.goal_tol_x:
            self._set(DockState.DOCKED, now, f"Đã dock (còn {100 * remaining:.1f} cm)")
            self._v = self._w = 0.0
            return 0.0, 0.0
        if remaining < p.align_at and not self._aligned:
            e = path_error(*target_base, backward=p.backward)
            if abs(e.lateral) > p.align_tol_y or abs(math.degrees(e.heading)) > p.align_tol_yaw_deg:
                self._fail_or_retry(now, f"Chưa thẳng hàng: lệch {100 * e.lateral:+.1f} cm, "
                                         f"{math.degrees(e.heading):+.1f}°")
                return self._limit(0.0, 0.0, dt)
            self._aligned = True
        if s == DockState.APPROACH:
            if remaining < p.blind_zone:
                self._set(DockState.BLIND, now, "Vào vùng mù — bám theo pose giữ trong odom")
            elif not fresh:
                self._fail_or_retry(now, "Mất dấu vật")
                return self._limit(0.0, 0.0, dt)
        if self.controller is not None:
            v, w = self.controller(*target_base, dt)
        else:
            v, w = smooth_control(*target_base, self.law, backward=p.backward)
        if self.state == DockState.BLIND and abs(v) > p.blind_speed:
            scale = p.blind_speed / abs(v)
            v, w = v * scale, w * scale
        return self._limit(v, w, dt)
