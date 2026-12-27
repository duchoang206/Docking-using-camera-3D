"""Gọi mã vật rồi xe tự vào: cả vòng từ hình của camera ảo, qua ứng dụng, tới xe ảo và ngược lại."""
import json
import math
import socket

import numpy as np
import pytest

from camera3d_docking.app import dock, engine as engine_module
from camera3d_docking.app.engine import Engine
from camera3d_docking.app.objects import DeclarationError
from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core.geometry import T_from_xyz_yaw, inv_T, pose2d

LOW_CAR = {"front": 450, "back": 450, "width": 600, "height": 250, "forks": False, "low": 250, "high": 420}
CART = {"name": "Xe đẩy", "kind": "legs", "code": "T7",
        "params": {"width": 800, "depth": 900, "height": 400, "leg": 40}}


class Bench:
    """Ứng dụng với camera ảo, xe ảo và đồng hồ do bài kiểm thử vặn: mỗi khung hình đúng 0,1 giây."""

    def __init__(self, folder, **settings):
        self.now, self.sent = 100.0, []
        self.e = Engine(folder, pace=False)
        self.e.clock = lambda: self.now
        for section, values in {"camera": {"kind": "synthetic"}, "demo": {"angle": 5, "lateral": 60, "distance": 1500},
                                **settings}.items():
            self.e.update(section, values)

    def step(self, n=1):
        for _ in range(n):
            self.now += 0.1
            self.e.step()
            self.sent.append(self.e.pose())
        return self.e.state()

    def until_over(self, frames=700):
        for _ in range(frames):
            if not self.step()["dock"]["running"]:
                return self.e.state()["dock"]
        raise AssertionError(f"chưa xong sau {frames} khung: {self.e.state()['dock']}")

    def where(self):
        """Chỗ đứng THẬT của xe trong hệ của vật: (vào sâu m, lệch trái m, xoay trái °)."""
        x, y, yaw = self.e.camera.object_pose
        at = pose2d(inv_T(T_from_xyz_yaw(x, y, 0.0, yaw)) @ T_from_xyz_yaw(*self.e.camera.car.pose[:2], 0.0,
                                                                         self.e.camera.car.pose[2]))
        return at[0], at[1], math.degrees(at[2])


def test_robot_calls_a_code_and_ends_up_in_the_pallet(tmp_path):
    b = Bench(tmp_path)
    s = b.step(2)
    assert s["dock"] is None and s["plan"]["goal_mm"] == -350 and "v" not in b.sent[-1] and s["object"]["code"] == "P1"
    plan = b.e.dock("p1")
    assert plan["way"] == "fork" and plan["problems"] == []
    s = b.step(2)
    assert s["dock"]["running"] and s["dock"]["lift_mm"] == 85 and b.where()[0] == pytest.approx(plan["start_mm"] / 1000)
    end = b.until_over()
    assert end["state"] == "DOCKED", end
    along, side, turn = b.where()
    assert along == pytest.approx(-0.35, abs=0.03) and abs(side) < 0.015 and abs(turn) < 1.5
    assert end["lift_mm"] == 150
    speeds = np.array([[p["v"], p["w"]] for p in b.sent if "v" in p])
    assert 0.15 < speeds[:, 0].max() <= 0.2 + 1e-9 and (speeds[-1] == 0).all()        # tới nơi thì bảo đứng lại
    assert b.sent[-1]["dock"]["state"] == "DOCKED" and b.sent[-1]["dock"]["lift_mm"] == 150
    b.step(3)
    assert b.e.state()["dock"]["state"] == "DOCKED" and b.where()[0] == pytest.approx(along, abs=0.01)     # vẫn đứng yên


def test_robot_that_backs_in_under_a_cart(tmp_path):
    """Đuôi xe là phía vào: lệnh chạy phải là lùi, và odometry của xe là của xe thật chứ không phải của camera."""
    b = Bench(tmp_path, robot={**LOW_CAR, "side": "back"}, demo={"angle": -4, "lateral": -80, "distance": 1500})
    b.e.save_object(CART)
    b.step(2)
    assert b.e.dock("T7")["way"] == "under"                     # đang đo pallet: tự đổi sang vật được gọi
    end = b.until_over()
    assert end["state"] == "DOCKED", end
    assert b.e.state()["object"]["code"] == "T7"
    along, side, turn = b.where()
    assert along == pytest.approx(0.45, abs=0.05) and abs(side) < 0.02
    assert abs(abs(turn) - 180) < 1.5                           # mũi xe thật quay ra ngoài
    driving = [p for p in b.sent if p.get("v")]
    assert min(p["v"] for p in driving) < -0.15 and max(p["v"] for p in driving) <= 0.0
    first = next(p for p in driving if p["ok"])
    assert first["object"][0] < -1.0 and first["goal"][0] < -1.5 and abs(first["goal"][2]) < 0.3       # vật ở sau lưng xe


def test_forklift_with_its_wheels_under_the_forks_backs_into_the_pallet(tmp_path):
    """Kiểu xe nâng tự hành hay gặp nhất: càng ở phía đuôi, bánh tải dưới càng, camera ở lưng càng nhìn về sau."""
    b = Bench(tmp_path, robot={**dict(dock.ROBOTS)["Xe nâng, bánh dưới càng"], "side": "back"}, mount={"x": -900},
              demo={"angle": 7, "lateral": 120, "distance": 2000})
    assert b.step(2)["pose"]["angle_deg"] == pytest.approx(7, abs=0.5)
    assert b.e.dock("P1")["goal_mm"] == 850                      # tâm xe dừng ở trong pallet
    end = b.until_over()
    assert end["state"] == "DOCKED", end
    along, side, turn = b.where()
    assert along == pytest.approx(0.85, abs=0.03) and abs(side) < 0.003 and abs(abs(turn) - 180) < 0.3
    assert max(p["v"] for p in b.sent if "v" in p) <= 0.0        # chỉ lùi, không tiến


def test_virtual_car_can_be_taken_back_out(tmp_path):
    b = Bench(tmp_path)
    b.step(2)
    b.e.dock("P1")
    b.step(40)
    d = b.e.state()["dock"]
    assert d["v"] > 0.1 and d["remaining_mm"] < 2000 and b.where()[0] > -2.4
    b.e.update("demo", {})                                 # không đổi số nào: chỉ đưa xe về chỗ cũ
    s = b.step(2)
    assert not s["dock"]["running"] and s["dock"]["v"] == 0.0 and b.where()[0] == pytest.approx(-2.55, abs=0.02)
    b.e.update("demo", {})
    assert b.step()["dock"] is None


def test_a_slow_computer_is_not_taken_for_silent_wheels(tmp_path):
    """Dựng mẫu hay đo một khung mất nửa giây: xe vẫn chạy và vẫn gửi odometry trong lúc đó."""
    b = Bench(tmp_path)
    b.step(2)
    build = b.e._build_pipe

    def slow():
        build()
        b.now += 0.6

    b.e._build_pipe = slow
    b.e.dock("P1")
    assert b.step(3)["dock"]["running"], b.e.state()["dock"]


def test_stop_and_changes_make_the_robot_stand_still(tmp_path):
    b = Bench(tmp_path)
    b.step(2)
    for why, action in (("lệnh", lambda: b.e.halt()), ("vừa đổi", lambda: b.e.update("robot", {"front": 320})),
                        ("vừa đổi", lambda: b.e.update("mount", {"x": 10})),
                        ("vừa đổi", lambda: b.e.save_object({**b.e.store.find("P1"), "name": "Khác"}))):
        b.e.dock("P1")
        b.step(20)
        assert b.sent[-1]["v"] > 0.1
        action()
        s = b.step()
        assert not s["dock"]["running"] and why in s["dock"]["message"], s["dock"]
        assert b.sent[-1]["v"] == b.sent[-1]["w"] == 0.0
        b.e.update("robot", {"front": 300})
        b.e.update("mount", {"x": 0})
        b.step(2)


@pytest.mark.parametrize("prepare, words", [
    (lambda b: b.e.update("robot", {"forks": False}), "càng"),
    (lambda b: b.e.update("robot", {"fork_outer": 685}), "không lọt"),
    (lambda b: b.e.save_object({**CART, "code": "P1"}), "P1.*Pallet"),
    (lambda b: b.e.dock("Z9"), "Z9"),
    (lambda b: b.e.dock(""), "mã"),
])
def test_dock_is_refused_with_a_reason(tmp_path, prepare, words):
    b = Bench(tmp_path)
    b.step(2)
    with pytest.raises(DeclarationError, match=words):
        prepare(b)
        b.e.dock("P1")
    assert b.step()["dock"] is None and "v" not in b.sent[-1]


def test_dock_needs_a_working_measurement(tmp_path):
    """Lidar 2D quét ngang quá cao thì không trúng vật: không nhận lệnh, và đang chạy thì dừng chứ không chờ mãi."""
    b = Bench(tmp_path, camera={"kind": "lidar-2d"})
    b.step(2)
    b.e.update("mount", {"auto": False, "height": 500})
    b.step(2)
    assert b.e.state()["status"] == "SETUP_ERROR"
    with pytest.raises(DeclarationError, match="không trúng"):
        b.e.dock("P1")
    b.e.update("mount", {"height": 110})
    b.step(2)
    b.e.save_object({"name": "Bục thấp", "kind": "box", "code": "B9", "params": {"width": 600, "depth": 400, "height": 80}})
    b.e.dock("B9")
    end = b.until_over(20)
    assert end["state"] == "FAILED" and "không trúng" in end["message"]


def test_nothing_else_is_measured_while_the_robot_is_going_in(tmp_path):
    b = Bench(tmp_path)
    b.step(2)
    b.e.dock("P1")
    b.step(2)
    for busy in (b.e.zero, lambda: b.e.check({"angle": 0}), lambda: b.e.scan("x")):
        with pytest.raises(DeclarationError, match="Xe đang vào"):
            busy()
    assert b.step()["dock"]["running"]
    assert b.e.dock("P1")["way"] == "fork" and b.step()["dock"]["running"]     # gọi lại đúng mã đang vào: cứ đi tiếp


# ------------------------------------------------------------------ xe thật
class RealCar(SyntheticCamera):
    """Camera "thật" gắn trên một xe đang nghe lệnh UDP của ứng dụng và gửi odometry về, 50 lần mỗi giây."""

    def __init__(self, bench, **options):
        super().__init__(boxes=bench.boxes, mount=(0.4, 0.3, 10.0), **options)
        self.bench, self.v, self.w, self.quiet = bench, 0.0, 0.0, False
        self.rx, self.to, self.shortest = bench.rx, None, 0.0

    def read(self, timeout=2.0):
        while True:
            try:
                m = json.loads(self.rx.recv(8192))
                self.v, self.w = (m.get("v", 0.0), m.get("w", 0.0)) if m["ok"] else (0.0, 0.0)
                self.bench.heard.append(m)
            except OSError:
                break
        x, y, a = self.robot_pose
        for _ in range(5):
            x, y, a = x + 0.02 * self.v * math.cos(a), y + 0.02 * self.v * math.sin(a), a + 0.02 * self.w
            if self.to and not self.quiet:
                self.rx.sendto(json.dumps({"x": x - 2, "y": y + 1, "yaw": a}).encode(), self.to)
        self.robot_pose = (x, y, a)
        frame = super().read(timeout)
        if math.hypot(self.object_pose[0] - x, self.object_pose[1] - y) < self.shortest:
            frame.depth[:] = 0
        frame.stamp = self.bench.now
        return frame


@pytest.fixture
def real(tmp_path):
    rx, free = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
    for s in (rx, free):
        s.bind(("127.0.0.1", 0))
        s.setblocking(False)
    port = free.getsockname()[1]
    free.close()
    b = Bench(tmp_path, camera={"kind": "realsense"}, mount={"x": 400},
              output={"udp": f"127.0.0.1:{rx.getsockname()[1]}", "odom": port})
    b.rx, b.heard, b.port = rx, [], port
    b.boxes = engine_module.objects.build({"kind": "pallet"}).boxes
    b.camera = RealCar(b, distance=2.2, lateral=0.08, yaw_deg=-3.0)
    b.e.local, b.e.open_camera = ("realsense",), lambda name, **k: b.camera
    yield b
    b.e.close()
    rx.close()


def test_real_robot_must_be_declared_and_must_send_odometry(real):
    real.step(2)
    with pytest.raises(DeclarationError, match="số đo của xe"):
        real.e.dock("P1")
    real.e.update("robot", {"ready": True})
    real.step(2)
    with pytest.raises(DeclarationError, match="odometry"):
        real.e.dock("P1")
    assert real.step()["dock"] is None


def test_real_robot_calls_over_udp_and_is_driven_in(real):
    real.e.update("robot", {"ready": True})
    real.camera.to = ("127.0.0.1", real.port)
    real.step(3)
    real.rx.sendto(b'{"dock": "p1"}', real.camera.to)
    real.step(2)
    end = real.until_over()
    assert end["state"] == "DOCKED", end
    real.step()
    x, y, yaw = real.camera.object_pose
    along, side, turn = pose2d(inv_T(T_from_xyz_yaw(x, y, 0.0, yaw)) @ T_from_xyz_yaw(*real.camera.robot_pose[:2], 0.0,
                                                                                     real.camera.robot_pose[2]))
    assert along == pytest.approx(-0.35, abs=0.03) and abs(side) < 0.01 and abs(math.degrees(turn)) < 1.0
    assert {"WAIT_DETECTION", "APPROACH", "DOCKED"} <= {m["dock"]["state"] for m in real.heard if "dock" in m}


def test_last_stretch_works_when_the_camera_is_too_close_to_measure_anything(real):
    """D435 không đo được gần hơn khoảng 0,3 m: khung hình rỗng, xe đi nốt theo odometry."""
    real.e.update("robot", {"ready": True})
    real.camera.to, real.camera.shortest = ("127.0.0.1", real.port), 0.80
    real.step(3)
    real.e.dock("P1")
    end = real.until_over()
    assert end["state"] == "DOCKED", end
    assert math.hypot(real.camera.object_pose[0] - real.camera.robot_pose[0],
                      real.camera.object_pose[1] - real.camera.robot_pose[1]) == pytest.approx(0.35, abs=0.03)


def test_a_call_that_is_sent_again_and_again_counts_once(real):
    """Robot gửi lệnh gọi liên tục cho chắc: vào tới nơi rồi không được tự vào lại lần nữa."""
    real.camera.to = ("127.0.0.1", real.port)
    real.step(3)
    asked = []
    real.e.dock = lambda code: asked.append(code)
    for _ in range(30):
        real.rx.sendto(b'{"dock": "P1"}', real.camera.to)
        real.step()
    assert asked == ["P1"]
    real.step(15)                                          # im hơn một giây rồi gọi: là lần gọi mới
    real.rx.sendto(b'{"dock": "P1"}', real.camera.to)
    real.step(2)
    assert asked == ["P1", "P1"]


def test_real_camera_left_at_the_robot_centre_is_pointed_out(real):
    real.step(2)
    assert not any("tâm xe" in n for n in real.e.state()["plan"]["notes"])
    real.e.update("mount", {"x": 0})
    real.step(2)
    assert any("tâm xe" in n for n in real.e.state()["plan"]["notes"])


def test_real_robot_stops_when_its_odometry_stops_or_it_says_so(real):
    real.e.update("robot", {"ready": True})
    real.camera.to = ("127.0.0.1", real.port)
    real.step(3)
    real.e.dock("P1")
    real.step(20)
    assert real.camera.v > 0.1
    real.rx.sendto(b'{"dock": ""}', real.camera.to)
    real.step(2)
    assert real.camera.v == 0.0 and real.e.state()["dock"]["state"] == "IDLE"
    real.e.dock("P1")
    real.step(20)
    assert real.camera.v > 0.1
    real.camera.quiet = True
    real.step(6)
    assert real.camera.v == 0.0 and real.e.state()["dock"]["state"] == "FAILED"
    assert "odometry" in real.e.state()["dock"]["message"]


def test_robot_is_told_when_its_call_is_refused(real):
    real.camera.to = ("127.0.0.1", real.port)
    real.step(3)
    real.rx.sendto(b'{"dock": "Z9"}', real.camera.to)
    real.step(3)
    d = real.heard[-1]["dock"]
    assert d["code"] == "Z9" and d["state"] == "FAILED" and "Z9" in d["message"] and not d["running"]


def test_losing_the_camera_ends_the_run(real):
    real.e.update("robot", {"ready": True})
    real.camera.to = ("127.0.0.1", real.port)
    real.step(3)
    real.e.dock("P1")
    real.step(10)

    def unplugged(timeout=2.0):
        raise engine_module.CameraError("rút dây")

    real.camera.read = unplugged
    real.now += 0.1
    real.e.step()
    s = real.e.state()
    assert s["status"] == "NO_CAMERA" and s["dock"]["state"] == "FAILED" and "camera" in s["dock"]["message"].lower()
    assert not real.e.pose()["ok"] and real.e.pose()["v"] == 0.0
