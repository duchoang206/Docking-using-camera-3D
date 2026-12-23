"""Điều khiển docking bằng PID — thay cho luật Park–Kuipers khi robot/vi điều khiển đang dùng PID.

Đầu vào là ba sai số so với đường vào (``control.path_error``): remaining, lateral, heading.
Xe hai bánh vi sai không đi ngang được, nên lệch ngang phải sửa qua góc lái -> PID TẦNG:

    lateral --PI--> góc lái mong muốn --(trừ heading)--PID--> ω          remaining --P--> v

Đưa thẳng ``lateral`` vào ω (một tầng) sẽ dao động: từ ω tới lệch ngang là hai lần tích phân.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .control import _wrap, path_error


def wheel_speeds(v: float, w: float, track: float):
    """(trái, phải) m/s của xe vi sai có khoảng cách hai bánh ``track`` (m)."""
    return v - 0.5 * w * track, v + 0.5 * w * track


class PID:
    """PID rời rạc: chống bão hòa tích phân (dừng cộng dồn khi đầu ra đã chạm giới hạn), lọc đạo hàm."""

    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0, limit: float = math.inf,
                 d_tau: float = 0.15):
        self.kp, self.ki, self.kd, self.limit, self.d_tau = kp, ki, kd, limit, d_tau
        self.reset()

    def reset(self) -> None:
        self.i = self.d = 0.0
        self.prev = None

    def __call__(self, error: float, dt: float) -> float:
        if self.prev is not None and dt > 0.0:
            a = dt / (self.d_tau + dt)             # đạo hàm tín hiệu camera rất nhiễu -> lọc bậc 1
            self.d += a * ((error - self.prev) / dt - self.d)
        self.prev = error
        i_new = self.i + self.ki * error * dt
        out = self.kp * error + i_new + self.kd * self.d
        if abs(out) <= self.limit or out * error < 0.0:
            self.i = i_new
        return min(max(out, -self.limit), self.limit)


@dataclass
class PidLawParams:
    kp_dist: float = 0.6             # quãng còn lại (m) -> v (m/s)
    kp_lat: float = 4.0              # lệch ngang (m) -> góc lái mong muốn (rad). 1/kp_lat = quãng
                                     # đường (m) để lệch ngang còn 37%
    ki_lat: float = 0.0              # để 0: quãng docking ngắn, tích phân chỉ gây vọt lố (đo: 2 cm)
    heading_max_deg: float = 30.0    # góc cắt vào đường tối đa
    kp_yaw: float = 2.0              # lệch góc (rad) -> ω (rad/s). Giữ kp_yaw >= 2.5·v_max·kp_lat
    ki_yaw: float = 0.0
    kd_yaw: float = 0.0
    v_max: float = 0.2
    v_min: float = 0.02
    w_max: float = 0.6


class PidController:
    """controller(x, y, yaw, dt) -> (v, ω); (x, y, yaw) là đích trong base_link."""

    def __init__(self, params: PidLawParams | None = None, backward: bool = False):
        self.p = p = params or PidLawParams()
        self.backward = backward
        self.lateral = PID(p.kp_lat, p.ki_lat, limit=math.radians(p.heading_max_deg))
        self.heading = PID(p.kp_yaw, p.ki_yaw, p.kd_yaw, limit=p.w_max)

    def reset(self) -> None:
        self.lateral.reset()
        self.heading.reset()

    def __call__(self, x: float, y: float, yaw: float, dt: float):
        p = self.p
        e = path_error(x, y, yaw, self.backward)
        steer = -self.lateral(e.lateral, dt)       # lệch trái -> hướng mũi sang phải
        if self.backward:                          # chạy lùi thì mũi xe quay ngược lại
            steer = -steer
        dev = _wrap(steer - e.heading)
        w = self.heading(dev, dt)
        v = min(max(p.kp_dist * e.remaining, p.v_min), p.v_max)
        # Chưa đúng hướng thì đi chậm lại, để dành quãng đường cho việc sửa lệch ngang.
        v = max(v * max(math.cos(min(abs(dev) * 2.0, math.pi / 2)), 0.0), p.v_min)
        return (-v if self.backward else v), w
