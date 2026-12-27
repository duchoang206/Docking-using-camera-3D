"""Xe vào vật ra sao: từ khai báo của vật và của xe tính điểm dừng, điểm bắt đầu, rồi lái xe vào.

    p = plan(spec, objects.build(spec), robot, camera_x)     # spec["dock"]: cách vào; robot: các ô trong ROBOT (mm)
    run = Run(spec, p, robot)
    v, w = run.step(now, fix, odom)                          # mỗi khung hình, tới khi run.over

Trục như ``DockingPipeline``: gốc ở giữa mặt trước vật, +x đi vào trong. "Phía trước" của xe ở đây luôn là phía vào vật;
xe vào bằng đuôi thì đổi sang hệ thật của nó ở chỗ nhận odometry và chỗ gửi lệnh (``turned``).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from ..core.control import DockingFSM, DockState, FsmParams, path_error
from ..core.geometry import wrap_angle
from ..core.pid import PidController, PidLawParams
from ..core.pipeline import OdomBuffer
from .objects import WAYS, Field

FORKS = ("forks", (True,))
ROBOT = (
    Field("ready", "Các số dưới đây đúng với xe thật", False, type="bool",
          hint="chưa đánh dấu thì chỉ cho xe ảo chạy, không cho xe thật chạy"),
    Field("side", "Xe vào vật bằng", "front", type="choice", choices=(("front", "Đầu xe"), ("back", "Đuôi xe")),
          hint="phía có camera"),
    Field("front", "Tâm xe tới mép phía vào", 300.0, -2500.0, 3000.0,
          hint="tâm xe: giữa hai bánh cố định; có càng thì tính tới lưng càng, bánh nằm dưới càng thì nhập số âm"),
    Field("back", "Tâm xe tới mép phía kia", 500.0, 0.0, 3000.0),
    Field("width", "Rộng xe", 700.0, 100.0, 3000.0),
    Field("height", "Cao xe", 1200.0, 50.0, 4000.0),
    Field("speed", "Chạy vào nhanh nhất", 200.0, 30.0, 400.0, "mm/s"),
    Field("forks", "Xe có càng", True, type="bool"),
    Field("fork_length", "Dài càng", 1150.0, 100.0, 2500.0, when=FORKS),
    Field("fork_outer", "Rộng phủ bì hai càng", 540.0, 100.0, 2000.0, when=FORKS),
    Field("fork_width", "Rộng một càng", 160.0, 20.0, 500.0, when=FORKS),
    Field("fork_thick", "Dày càng", 45.0, 5.0, 200.0, when=FORKS),
    Field("low", "Mặt nâng khi hạ hết", 85.0, 0.0, 3000.0, hint="mặt trên càng hoặc bàn nâng, tính từ sàn"),
    Field("high", "Mặt nâng khi nâng hết", 205.0, 0.0, 6000.0),
)

# Số mẫu để thử với xe ảo và để sửa lại cho nhanh; ``ready`` tắt vì chưa phải số của xe thật.
ROBOTS = (
    ("Xe nâng có càng", {f.key: f.default for f in ROBOT}),
    ("Xe nâng, bánh dưới càng", {f.key: f.default for f in ROBOT} | {"front": -900.0, "back": 1600.0}),
    ("Xe thấp chui gầm", {"ready": False, "front": 450.0, "back": 450.0, "width": 600.0, "height": 250.0, "forks": False,
                          "low": 250.0, "high": 420.0}),
    ("Xe thường, dừng trước vật", {"ready": False, "front": 350.0, "back": 350.0, "width": 500.0, "height": 400.0,
                                   "forks": False, "low": 0.0, "high": 0.0}),
)

TITLES = {"WAIT_DETECTION": "Đang tìm vật", "APPROACH": "Đang vào", "BLIND": "Đang vào, đoạn cuối",
          "RETREAT": "Đang lùi ra để vào lại", "DOCKED": "Đã vào đúng chỗ", "FAILED": "Không vào được", "IDLE": "Đã dừng"}
CLOSE, STRAIGHT = 0.10, 1.0      # mũi xe còn cách mặt vật CLOSE (m) thì phải thẳng rồi, và cần STRAIGHT (m) để lấy thẳng
SETTLE = 0.3                     # dừng trước mặt thì thêm chừng này: không được nắn tiếp trong lúc đi vào vật
CAMERA_NEAR, CAMERA_FAR = 1.0, 2.6                       # lúc bắt đầu camera nên cách mặt vật trong khoảng này (m)
# Lệch hơn chừng này (m, độ) thì không vào. Không có odometry thì phải gần thẳng sẵn: bẻ lái gắt là vật ra khỏi hình.
MAX_SIDE, MAX_ANGLE = 0.35, 25.0
MAX_SIDE_BY_SIGHT, MAX_ANGLE_BY_SIGHT = 0.10, 10.0
# Đang lái mà không thấy vật thì giữ vị trí theo odometry chừng này giây: máy trạng thái tự lo việc mất dấu, và lùi ra
# cũng cần biết mình đang ở đâu.
HOLD = 15.0


@dataclass(frozen=True)
class Plan:
    """Mọi độ dài tính bằng mét."""
    way: str                     # fork | under | front
    goal: float                  # tâm xe khi dừng, trên trục của vật; âm: còn ở trước mặt vật
    start: float                 # tâm xe khi bắt đầu vào, cùng trục
    reach: float                 # tâm xe tới chỗ nhô ra xa nhất ở phía vào (mũi càng, hoặc mép xe)
    needs_odom: bool             # đoạn cuối camera quá gần, phải đi theo odometry
    align_at: float = CLOSE      # còn cách điểm dừng chừng này thì phải thẳng hàng rồi
    tol_y: float = 0.03
    tol_yaw_deg: float = 2.0
    clear: float | None = None   # khe hở nhỏ nhất hai bên càng hoặc hai bên xe
    lift_in: float | None = None     # mặt nâng lúc đi vào
    lift_up: float | None = None     # mặt nâng sau khi đã vào
    band: tuple = (0.0, 0.0)     # phần đi vào vật nằm từ độ cao nào tới độ cao nào: càng, hoặc cả thân xe
    problems: tuple = ()         # có cái nào thì không cho chạy
    notes: tuple = ()            # chạy được nhưng nên biết

    def view(self) -> dict:
        """Cho giao diện và robot, tính bằng mm."""
        out = {f"{k}_mm": None if v is None else round(1000 * v) for k, v in (
            ("goal", self.goal), ("start", self.start), ("reach", self.reach), ("clear", self.clear),
            ("lift_in", self.lift_in), ("lift_up", self.lift_up))}
        return {"way": self.way, "title": dict(WAYS)[self.way], **out, "band_mm": [round(1000 * v) for v in self.band],
                "needs_odom": self.needs_odom,
                "problems": list(self.problems), "notes": list(self.notes)}


def _solids(model) -> tuple:
    """Hai góc đối nhau của từng khối, (N, 3) mỗi mảng. Vật quét hoặc bản vẽ CAD: mỗi điểm bề mặt là một khối nhỏ."""
    if not model.boxes:
        P = model.template.points
        gap = float(np.median(model.template.kdtree().query(P[::20], k=2)[0][:, 1]))
        return P - 0.75 * gap, P + 0.75 * gap
    c, s = (np.abs([f(b.yaw) for b in model.boxes]) for f in (np.cos, np.sin))
    mid, size = np.array([b.center for b in model.boxes]), np.array([b.size for b in model.boxes])
    half = np.c_[c * size[:, 0] + s * size[:, 1], s * size[:, 0] + c * size[:, 1], size[:, 2]] / 2
    return mid - half, mid + half


class _Space:
    """Phần rỗng của vật trên quãng đường xe đi vào sâu ``depth``."""

    def __init__(self, model, depth: float):
        lo, hi = _solids(model)
        k = (hi[:, 0] > 0.0) & (lo[:, 0] < depth)
        self.lo, self.hi = lo[k], hi[k]

    def opening(self, centres) -> tuple | None:
        """(đáy, trần) của khoảng trống thấp nhất tại các vị trí ngang này; None: đặc, hoặc không có gì ở trên."""
        k = np.any([(self.lo[:, 1] < y + 0.02) & (self.hi[:, 1] > y - 0.02) for y in centres], axis=0)
        bottom = 0.0
        for a, b in sorted(zip(self.lo[k, 2], self.hi[k, 2])):
            if a - bottom > 0.02:
                return bottom, float(a)
            bottom = max(bottom, float(b))
        return None

    def clear(self, centre: float, width: float, bottom: float, top: float) -> float:
        """Khe hở nhỏ nhất ở hai bên một dải rộng ``width`` nằm giữa hai độ cao; âm: đụng."""
        k = (self.lo[:, 2] < top - 1e-6) & (self.hi[:, 2] > bottom + 1e-6)
        a, b = self.lo[k, 1], self.hi[k, 1]
        side = np.where(b <= centre, centre - b, np.where(a >= centre, a - centre, 0.0))
        return float(side.min()) - width / 2 if len(side) else math.inf


def _mm(v: float) -> str:
    return f"{1000 * v:.0f} mm"


def _odd_body(car: dict) -> list:
    """Vấn đề của số đo thân xe, khi các số không thể cùng đúng."""
    if car["front"] < 0 and not car["forks"]:
        return ["Tâm xe tới mép phía vào chỉ âm khi xe có càng và bánh nằm dưới càng"]
    if car["front"] + car["back"] < 0.1:
        return [f"Tâm xe tới hai mép cộng lại phải ra chiều dài thân xe, đang là {_mm(car['front'] + car['back'])}"]
    return []


def _with_forks(space: _Space, way: dict, car: dict) -> tuple:
    """(khe hở, độ cao lúc vào, độ cao nâng, vấn đề, lưu ý) khi xỏ càng."""
    y, thick = (car["fork_outer"] - car["fork_width"]) / 2, car["fork_thick"]
    if y <= car["fork_width"] / 2:
        return None, None, None, ["Rộng phủ bì hai càng phải lớn hơn hai lần bề rộng một càng"], []
    hole = space.opening((-y, y))
    if hole is None:
        return None, None, None, ["Càng không lọt: chỗ hai càng đi vào là khối đặc"], []
    lift_in = way["lift_in"] or min(max((sum(hole) + thick) / 2, car["low"]), car["high"])
    lift_up = way["lift_up"] or min(hole[1] + 0.05, car["high"])
    if lift_in > hole[1] - 0.002 or 0.0 < hole[0] > lift_in - thick - 0.002:
        return None, lift_in, lift_up, [
            f"Càng không lọt hốc: hốc từ {_mm(hole[0])} đến {_mm(hole[1])} tính từ sàn, càng dày {_mm(thick)} có mặt trên "
            f"ở {_mm(lift_in)}"], []
    clear = min(space.clear(s * y, car["fork_width"], lift_in - thick, lift_in) for s in (-1, 1))
    if clear < 0.003:
        return clear, lift_in, lift_up, [
            f"Càng không lọt hốc: hai càng rộng phủ bì {_mm(car['fork_outer'])}, mỗi càng rộng {_mm(car['fork_width'])}, "
            "đụng chân của vật"], []
    notes = []
    if clear < 0.015:
        notes.append(f"Khe hở bên càng chỉ còn {_mm(clear)}: phải đo kiểm kỹ trước khi cho chạy")
    if lift_up < hole[1] + 0.005:
        notes.append(f"Càng nâng tới {_mm(lift_up)} vẫn chưa chạm gầm vật cao {_mm(hole[1])}")
    return clear, lift_in, lift_up, [], notes


def _underneath(space: _Space, way: dict, car: dict) -> tuple:
    """Như ``_with_forks`` khi chui gầm."""
    low, height, width = car["low"], car["height"], car["width"]
    hole = space.opening((0.0,))
    if hole is None or hole[0] > 0.0:
        return None, low, None, ["Xe không chui được: ngay giữa vật có phần chắn sát sàn"], []
    lift_up = way["lift_up"] or min(hole[1] + 0.02, car["high"])
    if height > hole[1] - 0.005:
        return None, low, lift_up, [f"Xe cao {_mm(height)} không chui lọt: gầm vật chỉ cao {_mm(hole[1])}"], []
    clear = space.clear(0.0, width, 0.0, height)
    if clear < 0.005:
        return clear, low, lift_up, [f"Xe rộng {_mm(width)} không lọt giữa hai chân cách nhau "
                                     f"{_mm(2 * clear + width)}"], []
    notes = []
    if clear < 0.05:
        notes.append(f"Khe hở mỗi bên xe chỉ {_mm(clear)}, nên có từ 50 mm")
    if lift_up < hole[1] + 0.005:
        notes.append(f"Mặt nâng lên tới {_mm(lift_up)} vẫn chưa chạm gầm vật cao {_mm(hole[1])}")
    return clear, low, lift_up, [], notes


def plan(spec: dict, model, robot: dict, camera_x: float = 0.0) -> Plan:
    """``robot``: giá trị các ô trong ``ROBOT``. ``camera_x``: camera nằm trước tâm xe bao xa (m)."""
    lengths = {f.key for f in ROBOT if f.unit in ("mm", "mm/s") and f.type == "number"}
    car = {k: v / 1000 if k in lengths else v for k, v in robot.items()}
    way = {k: v / 1000 if k != "way" else v for k, v in spec["dock"].items()}
    width, depth, _ = model.size
    kind, forks = way["way"], car["fork_length"] if car["forks"] else 0.0
    reach = car["front"] + forks
    goal = {"fork": -(way["gap"] + car["front"]), "under": depth / 2 + way["offset"], "front": -(way["gap"] + reach)}[kind]
    enter = goal + reach                                     # mũi xe vào sâu trong vật bao nhiêu
    clear = lift_in = lift_up = None
    problems, notes = _odd_body(car), []
    if not problems and kind == "fork" and not forks:
        problems = ["Xe chưa có càng: vào Cài đặt, phần Xe, đánh dấu Xe có càng rồi nhập cỡ càng"]
    elif not problems and kind != "front":
        check = _with_forks if kind == "fork" else _underneath
        clear, lift_in, lift_up, problems, notes = check(_Space(model, enter), way, car)
    if kind == "fork" and not problems and spec["kind"] != "scan" and enter > depth + 0.01:
        notes.append(f"Càng thò ra sau vật {_mm(enter - depth)}: phía sau phải trống")
    if forks and camera_x > car["front"] + 0.15:
        notes.append(f"Camera đang khai nằm trước lưng càng {_mm(camera_x - car['front'])}, giữa hai càng. Không phải vậy thì "
                     f"vào Cài đặt sửa ô Nằm trước tâm xe (gắn ngay lưng càng thì nhập {robot['front']:.0f})")
    run_up = CLOSE + STRAIGHT + (SETTLE if kind == "front" else 0.0)
    tip = way["start"] or max(run_up, CAMERA_NEAR + camera_x - reach)
    if tip < 0.9 * STRAIGHT:
        notes.append(f"Quãng lấy thẳng hàng chỉ {_mm(tip)} là ngắn: nên bắt đầu từ {_mm(run_up)}")
    if tip + reach - camera_x > CAMERA_FAR:
        notes.append(f"Lúc bắt đầu camera cách vật {_mm(tip + reach - camera_x)}, xa quá nên dễ không nhận ra vật")
    tight = None if clear is None or clear < 0 else 0.6 * clear
    return Plan(
        kind, goal, -(tip + reach), reach, needs_odom=-goal - camera_x < max(0.30, 0.65 * width),
        align_at=max(enter, 0.0) + CLOSE,
        tol_y=0.03 if tight is None else min(0.03, max(0.005, tight)),
        tol_yaw_deg=2.0 if tight is None else min(2.0, max(0.4, math.degrees(tight / max(enter, 0.1)))),
        clear=clear, lift_in=lift_in, lift_up=lift_up,
        band=((0.0, car["height"]) if kind != "fork" else (0.0, 0.0) if lift_in is None
              else (lift_in - car["fork_thick"], lift_in)),
        problems=tuple(problems), notes=tuple(notes))


def shape(robot: dict) -> list:
    """Hình xe nhìn từ trên xuống: thân xe rồi hai càng, mỗi hình chữ nhật [x1, y1, x2, y2] (mm), x tới phía vào vật."""
    out = [[-robot["back"], -robot["width"] / 2, robot["front"], robot["width"] / 2]]
    if robot["forks"]:
        half = robot["fork_outer"] / 2
        for y in (half - robot["fork_width"], -half):
            out.append([robot["front"], y, robot["front"] + robot["fork_length"], y + robot["fork_width"]])
    return [[round(v) for v in r] for r in out]


def turned(fix):
    """``DockFix`` đổi sang hệ thật của xe vào vật bằng đuôi: mũi xe quay ra phía ngoài."""
    def flip(p):
        return None if p is None else (-p[0], -p[1], wrap_angle(p[2] + math.pi))

    def back(p):                                             # chỗ đứng của xe: cả xe lẫn đích cùng quay ngược
        return None if p is None else (-p[0], -p[1], p[2])

    def fixed(p):
        return None if p is None else (p[0], p[1], wrap_angle(p[2] + math.pi))

    goal = back(fix.goal)
    return replace(fix, object=flip(fix.object), goal=goal, staging=back(fix.staging),
                   error=path_error(*goal, backward=True), goal_fixed=fixed(fix.goal_fixed),
                   staging_fixed=fixed(fix.staging_fixed))


class Run:
    """Một lượt vào vật: máy trạng thái và bộ PID, thông số lấy từ ``Plan``."""

    def __init__(self, spec: dict, plan: Plan, robot: dict):
        self.code, self.name, self.plan, self.fix = spec["code"], spec["name"], plan, None
        v = robot["speed"] / 1000
        self.fsm = DockingFSM(
            params=FsmParams(align_at=plan.align_at, align_tol_y=plan.tol_y, align_tol_yaw_deg=plan.tol_yaw_deg,
                             retreat_distance=0.8, blind_speed=min(0.08, v), detection_timeout=8.0,
                             lost_timeout=3.0,        # đang bẻ lái thì mép vật hay ra khỏi hình: odometry giữ được vị trí
                             approach_timeout=60.0 + 4.0 * (plan.goal - plan.start) / v),
            controller=PidController(PidLawParams(v_max=v, kp_yaw=max(2.0, 2.5 * v * PidLawParams.kp_lat))))
        self.fsm.state, self.fsm.message, self._started = DockState.WAIT_DETECTION, "Đang chờ thấy vật", False

    @property
    def over(self) -> bool:
        return self.fsm.state in (DockState.DOCKED, DockState.FAILED, DockState.IDLE)

    def step(self, now: float, fix, odom) -> tuple:
        """Tốc độ (v, ω) cho xe. ``fix``: ``DockFix`` hoặc None; ``odom``: chỗ đứng của xe theo bánh xe, None: không có."""
        if self.over:
            return 0.0, 0.0
        if not self._started:                                # vật vừa đổi thì phải dựng mẫu mất vài giây: giờ mới tính
            self.fsm.start(now)
            self._started = True
        if self.plan.needs_odom and odom is None:
            return self.fail("Xe ngừng gửi odometry nên không đi được đoạn camera không còn thấy vật")
        if fix is not None and self.fsm.state == DockState.WAIT_DETECTION and not self.fsm.retries:
            side, angle = (MAX_SIDE, MAX_ANGLE) if odom is not None else (MAX_SIDE_BY_SIGHT, MAX_ANGLE_BY_SIGHT)
            why = "mới vào được" if odom is not None else "mới vào được khi xe không gửi odometry"
            e = path_error(*fix.goal)
            if abs(e.lateral) > side:
                return self.fail(f"Xe đang lệch ngang {_mm(abs(e.lateral))}, phải dưới {_mm(side)} {why}")
            if abs(math.degrees(e.heading)) > angle:
                return self.fail(f"Xe đang xoay lệch {abs(math.degrees(e.heading)):.0f}°, phải dưới {angle:.0f}° {why}")
        self.fix = fix or self.fix
        return self.fsm.step(now, fix.goal if fix else None, fix.detection_age if fix else None)

    def fail(self, why: str) -> tuple:
        self.stop(why)
        self.fsm.state = DockState.FAILED
        return 0.0, 0.0

    def stop(self, why: str) -> None:
        self.fsm.cancel()
        self.fsm.message = why

    def view(self) -> dict:
        s, p, e = self.fsm.state, self.plan, self.fix and self.fix.error
        lift = p.lift_up if s == DockState.DOCKED else p.lift_in
        return {"code": self.code, "name": self.name, "way": p.way, "state": s.value, "title": TITLES[s.value],
                "message": self.fsm.message, "running": not self.over,
                "lift_mm": None if lift is None else round(1000 * lift),
                "remaining_mm": e and round(1000 * e.remaining, 1), "lateral_mm": e and round(1000 * e.lateral, 1),
                "angle_deg": e and round(-math.degrees(e.heading), 2)}


class Refusal:
    """Robot gọi mà không cho vào được: để nó đọc được lý do như một lượt đã hỏng."""
    over, fix = True, None

    def __init__(self, code: str, why: str):
        self.code, self.why = code, why

    def view(self) -> dict:
        return {"code": self.code, "name": "", "way": "", "state": "FAILED", "title": TITLES["FAILED"],
                "message": self.why, "running": False, "lift_mm": None, "remaining_mm": None, "lateral_mm": None,
                "angle_deg": None}


class VirtualCar:
    """Xe ảo chạy theo lệnh: động cơ trễ 0,15 s, bánh xe đo sai 1% quãng đường và trôi 0,5° mỗi mét.

    ``turn``: camera nhìn lệch khỏi mũi xe bao nhiêu (radian); ``path`` là đường đi thật, theo hướng camera nhìn.
    """
    LAG, STEP, SCALE, DRIFT = 0.15, 0.02, 1.01, math.radians(0.5)

    def __init__(self, turn: float = 0.0):
        self.command, self.v, self.w, self.turn = (0.0, 0.0), 0.0, 0.0, turn
        self.pose = self.odom = (0.0, 0.0, 0.0)              # chỗ đứng thật; chỗ đứng theo bánh xe
        self.time, self.path, self._heard = None, OdomBuffer(), []

    @property
    def seen(self) -> tuple:
        x, y, yaw = self.pose
        return x, y, yaw + self.turn

    def run(self, now: float) -> None:
        """Chạy tiếp tới thời điểm ``now``."""
        while self.time is None or self.time < now - 1e-9:
            dt = 0.0 if self.time is None else min(self.STEP, now - self.time)
            self.time = now if self.time is None else self.time + dt
            self.v += (self.command[0] - self.v) * dt / self.LAG
            self.w += (self.command[1] - self.w) * dt / self.LAG
            self.pose = self._move(self.pose, self.v * dt, self.w * dt)
            self.odom = self._move(self.odom, self.v * dt * self.SCALE, self.w * dt + self.DRIFT * abs(self.v) * dt)
            self.path.add(self.time, *self.seen)
            self._heard = [*self._heard[-99:], (self.time, *self.odom)]

    @staticmethod
    def _move(p, dist: float, turn: float) -> tuple:
        a = p[2] + 0.5 * turn
        return p[0] + dist * math.cos(a), p[1] + dist * math.sin(a), p[2] + turn

    def read_odom(self) -> list:
        """[(thời điểm, x, y, yaw)] từ lần đọc trước, như ``Links.read_odom``."""
        heard, self._heard = self._heard, []
        return heard
