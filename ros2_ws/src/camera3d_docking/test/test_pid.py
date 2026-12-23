"""core/pid.py + phần PID / chốt thẳng hàng của core/control.py"""
import math

import numpy as np
import pytest

from camera3d_docking.core import control as ctl
from camera3d_docking.core import geometry as g
from camera3d_docking.core import pid


def _goal_in_robot(robot):
    """Đích (0, 0, 0) của world nhìn từ robot (x, y, yaw)."""
    return g.pose2d(g.inv_T(g.T_from_xyz_yaw(robot[0], robot[1], 0.0, robot[2])))


def test_path_error_signs():
    e = ctl.path_error(*_goal_in_robot((-1.0, 0.2, math.radians(10))))
    assert e.remaining == pytest.approx(1.0)
    assert e.lateral == pytest.approx(0.2)                 # đứng bên trái đường vào
    assert math.degrees(e.heading) == pytest.approx(10.0)  # mũi quay trái
    assert ctl.path_error(*_goal_in_robot((1.0, 0.2, 0.0)), backward=True).remaining == pytest.approx(1.0)


def test_pid_antiwindup_and_filtered_derivative():
    c = pid.PID(kp=1.0, ki=1.0, limit=0.5)
    for _ in range(200):
        assert c(2.0, 0.05) == 0.5                         # bão hòa lâu
    assert c(-0.1, 0.05) < 0.0                             # đổi dấu là đầu ra đổi ngay, không ì
    d = pid.PID(kp=0.0, kd=1.0, d_tau=0.2)
    assert d(5.0, 0.05) == 0.0                             # lần đầu không giật đạo hàm
    assert 0.0 < d(6.0, 0.05) < 1.0 / 0.05                 # có lọc, nhỏ hơn sai phân thô


def test_wheel_speeds_turn_left_means_right_wheel_faster():
    left, right = pid.wheel_speeds(0.2, 0.5, track=0.4)
    assert (left, right) == pytest.approx((0.1, 0.3))


def _drive(robot, controller, backward=False, noise=0.0, seed=0, steer_bias=0.0, fsm=None):
    """Xe vi sai có trễ cơ cấu 0.15 s; trả (pose cuối, số chu kỳ)."""
    rng = np.random.default_rng(seed)
    dt, v, w = 0.05, 0.0, 0.0
    for k in range(3000):
        seen = tuple(np.add(robot, rng.normal(0, noise, 3))) if noise else robot
        goal = _goal_in_robot(seen)
        if fsm is not None:
            vc, wc = fsm.step(k * dt, goal, 0.0)
            if fsm.state in (ctl.DockState.DOCKED, ctl.DockState.FAILED):
                break
        else:
            if ctl.path_error(*goal, backward=backward).remaining <= 0.01:
                break
            vc, wc = controller(*goal, dt)
        v += (vc - v) * dt / 0.15
        w += (wc - w) * dt / 0.15
        x, y, th = robot
        robot = (x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th + (w + steer_bias * v) * dt)
    return robot, k


@pytest.mark.parametrize("backward", [False, True])
@pytest.mark.parametrize("lat,yaw_deg", [(0.3, 0.0), (-0.3, 15.0), (0.2, 20.0), (0.0, -20.0)])
def test_pid_docks_within_1cm_1deg(backward, lat, yaw_deg):
    """Tới hoặc lùi vào, có nhiễu đo 2 mm và xe bị lệch lái 9°/m."""
    start = (1.3 if backward else -1.3, lat, math.radians(yaw_deg))
    end, _ = _drive(start, pid.PidController(backward=backward), backward, noise=0.002, steer_bias=0.15)
    assert abs(end[1]) < 0.01 and abs(math.degrees(end[2])) < 1.5


def test_fsm_runs_pid_controller_to_docked():
    fsm = ctl.DockingFSM(controller=pid.PidController())
    fsm.start(0.0)
    end, _ = _drive((-1.4, 0.2, math.radians(-10)), None, fsm=fsm)
    assert fsm.state == ctl.DockState.DOCKED and fsm.retries == 0
    assert abs(end[0]) < 0.02 and abs(end[1]) < 0.01


def test_pid_is_straight_before_forks_enter_unlike_smooth_law():
    """Còn 0.5 m (càng bắt đầu vào hốc) PID phải thẳng rồi; Park–Kuipers chỉ thẳng khi tới đích."""
    def error_at_half_meter(controller):
        robot, dt = (-1.5, 0.3, math.radians(10)), 0.05
        while robot[0] < -0.5:
            v, w = controller(*_goal_in_robot(robot), dt)
            x, y, th = robot
            robot = (x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th + w * dt)
        return abs(robot[1]), abs(math.degrees(robot[2]))

    law = ctl.ControlLawParams()
    y_pid, yaw_pid = error_at_half_meter(pid.PidController())
    y_pk, yaw_pk = error_at_half_meter(lambda x, y, a, dt: ctl.smooth_control(x, y, a, law))
    assert y_pid < 0.005 and yaw_pid < 1.0
    assert y_pk > 0.02 and yaw_pk > 5.0


def test_fsm_backs_off_when_not_aligned_before_forks_enter():
    """Bắt đầu quá gần nên không kịp thẳng hàng: phải lùi ra thử lại chứ không đâm vào khối pallet."""
    p = ctl.FsmParams(align_at=0.5, align_tol_y=0.02, align_tol_yaw_deg=1.5, blind_zone=0.0,
                      retreat_distance=1.0)
    fsm = ctl.DockingFSM(params=p, controller=pid.PidController())
    fsm.start(0.0)
    start = (-0.7, 0.15, 0.0)
    end, _ = _drive(start, None, fsm=fsm)
    assert fsm.retries >= 1                                 # đã lùi ít nhất một lần
    assert fsm.state == ctl.DockState.DOCKED and abs(end[1]) < 0.02
    off = ctl.DockingFSM(params=ctl.FsmParams(blind_zone=0.0), controller=pid.PidController())
    off.start(0.0)
    _drive(start, None, fsm=off)
    assert off.retries == 0                                 # mặc định: không kiểm tra, như cũ
