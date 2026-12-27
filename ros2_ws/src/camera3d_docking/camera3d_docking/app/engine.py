"""Luồng đo của ứng dụng: camera hoặc lidar -> bộ nhận dạng -> trạng thái mới nhất cho giao diện và robot.

    e = Engine("du-lieu"); e.start(); e.state()["pose"]["angle_deg"]

Mọi hàm gọi được từ luồng khác. ``step()`` là một vòng đo, tách riêng để kiểm thử không cần luồng.
"""
from __future__ import annotations

import io
import json
import math
import threading
import time
import zipfile
from collections import deque
from contextlib import suppress
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from ..cameras import LOCAL, CameraError, open_first
from ..cameras import open_camera as open_local_camera
from ..cameras.lidar import MOUNTS, SyntheticLidar, save_scans
from ..cameras.remote import RemoteCamera
from ..cameras.virtual import SyntheticCamera, save_recording
from ..core import protocol
from ..core.calibration import Mount, find_floor
from ..core.cloud import finite_points
from ..core.estimator import EstimatorParams, Status
from ..core.geometry import R_LINK_FROM_OPTICAL, T_from_xyz_yaw, inv_T, pose2d, transform_points
from ..core.lidar import MODELS, LidarFrame, LidarPipeline
from ..core.pipeline import DockingPipeline, OdomBuffer
from ..core.shapes import camera_mount
from ..tools.live import Links
from . import check, dock, objects, picture, scan
from .objects import DeclarationError, Field, ObjectStore


SETTINGS = {
    "camera": (
        Field("kind", "Loại camera hoặc lidar", "auto", type="choice", choices=(
            ("auto", "Tự tìm camera đang cắm"), ("realsense", "Intel RealSense"), ("orbbec", "Orbbec"),
            ("oakd", "Luxonis OAK-D"), ("remote", "Camera hoặc lidar gửi qua mạng"),
            ("synthetic", "Camera ảo (chạy thử)"), ("lidar-3d-16", "Lidar ảo 16 tia (chạy thử)"),
            ("lidar-3d-32", "Lidar ảo 32 tia (chạy thử)"), ("lidar-livox", "Lidar ảo kiểu Livox (chạy thử)"),
            ("lidar-2d", "Lidar ảo 2D (chạy thử)"))),
        Field("serial", "Số serial", "", type="text", hint="chỉ cần khi cắm nhiều camera cùng loại")),
    "demo": (
        Field("angle", "Góc lệch thật", 8.0, -40.0, 40.0, "°"),
        Field("lateral", "Lệch ngang thật", 150.0, -600.0, 600.0),
        Field("distance", "Khoảng cách thật", 1500.0, 700.0, 2800.0)),
    "mount": (
        Field("auto", "Tự tính độ cao và độ nghiêng từ mặt sàn", True, type="bool",
              hint="lidar 2D không thấy sàn: bỏ chọn rồi nhập độ cao"),
        Field("height", "Độ cao", 300.0, 20.0, 2500.0, hint="từ sàn tới camera hoặc tia quét của lidar"),
        Field("pitch", "Chúc xuống", 10.0, -10.0, 60.0, "°"),
        Field("roll", "Nghiêng sang bên", 0.0, -15.0, 15.0, "°"),
        Field("x", "Nằm trước tâm xe", 0.0, -3000.0, 3000.0, hint="tính về phía xe vào vật; sai số này thì xe dừng sai chỗ"),
        Field("y", "Nằm bên trái tâm xe", 0.0, -1500.0, 1500.0, hint="nhìn về phía xe vào vật; nằm bên phải thì số âm"),
        Field("yaw", "Xoay sang trái", 0.0, -180.0, 180.0, "°")),
    "robot": dock.ROBOT,
    "output": (
        Field("udp", "Gửi UDP tới", "", type="address", hint="địa chỉ:cổng, ví dụ 192.168.1.50:5005"),
        Field("serial", "Cổng nối tiếp", "", type="text", hint="ví dụ COM5 hoặc /dev/ttyUSB0"),
        Field("baud", "Tốc độ cổng nối tiếp", 115200.0, 1200.0, 4000000.0, "baud"),
        Field("odom", "Nhận odometry ở cổng UDP", 0.0, 0.0, 65535.0, "",
              hint='xe gửi {"x", "y", "yaw"} (mét, radian) tới cổng này, ví dụ 5006; 0: không nhận')),
}

# Trạng thái -> (tiêu đề, người dùng nên làm gì). Lời giải thích kỹ thuật của bộ nhận dạng đi kèm ở "detail".
ADVICE = {
    "STARTING": ("Đang khởi động", "Chờ vài giây."),
    "PREPARING": ("Đang chuẩn bị vật", "Chờ vài giây."),
    "NO_CAMERA": ("Chưa thấy camera hoặc lidar", "Cắm camera vào cổng USB 3. Lidar thì chạy lidar_bridge để gửi dữ liệu "
                                                  "vào đây."),
    "NO_FLOOR": ("Chưa thấy mặt sàn", "Chúc camera xuống để thấy sàn trước vật, hoặc tự nhập độ cao camera "
                                      "trong phần Cài đặt."),
    Status.NO_POINTS.value: ("Chưa thấy vật", "Đặt vật trước camera, cách 0,5 đến 2,5 m, tốt nhất khoảng 1,2 m."),
    Status.NOT_FOUND.value: ("Chưa thấy vật", "Hướng camera vào mặt trước vật, cách 0,5 đến 2,5 m, tốt nhất khoảng "
                                                  "1,2 m."),
    Status.LOW_QUALITY.value: ("Thấy vật nhưng chưa khớp khai báo", "Kiểm tra kích thước đã khai, để vật cách đồ xung "
                                                                     "quanh ít nhất 10 cm, và lùi ra nếu đứng quá gần."),
    Status.DEGENERATE.value: ("Chưa đủ để tính góc", "Đưa cả mặt trước của vật vào giữa hình, hoặc lùi camera ra."),
    Status.AMBIGUOUS.value: ("Có hai vật giống nhau", "Xoay camera để trong hình chỉ còn một vật."),
    Status.BLOCKED.value: ("Hốc càng bị bịt", "Vật trước mặt là khối đặc hoặc hốc pallet có đồ chắn."),
    Status.BLIND.value: ("Camera quá gần vật", "Lùi ra để thấy đủ mặt trước."),
    "NO_HEIGHT": ("Chưa biết độ cao của lidar", "Lidar 2D không thấy sàn nên không tự tính được. Vào Cài đặt, bỏ chọn "
                                                 "phần tự tính từ mặt sàn rồi nhập độ cao từ sàn tới tia quét."),
    "SETUP_ERROR": ("Tia quét không trúng vật", ""),              # lời khuyên là lời giải thích của bộ đo, có số cụ thể
}
# Trong Docker trên Windows: hình do cửa sổ start.bat đọc rồi gửi vào.
NO_CAMERA_IN_DOCKER = ("Cắm camera vào cổng USB 3 và để cửa sổ start.bat mở. Lidar thì chạy lidar_bridge để gửi dữ liệu "
                       "vào đây.")


ZERO_FRAMES = 30                         # đặt mốc 0 theo chừng này khung hình


class Demo:
    """Phần chung của camera ảo và lidar ảo: chạy theo giờ thật, đổi được vật và chỗ đứng trong lúc chạy.

    Gắn trên một xe ảo (``car``): xe chạy theo lệnh, camera nhìn về phía xe vào vật (``turn``: đuôi xe).
    """
    pace, _due, turn, eye, clock = True, 0.0, 0.0, 0.0, staticmethod(time.monotonic)

    def show(self, model) -> None:
        """Vật ghép từ khối hộp thì chiếu khối hộp; vật quét và bản vẽ CAD thì dùng các điểm bề mặt."""
        self.boxes, self.dots = model.boxes, None
        if not model.boxes:
            self.dots = model.template.points
            self.gap = 1.5 * float(np.median(model.template.kdtree().query(self.dots[::20], k=2)[0][:, 1]))

    def aim(self, eye: float, turn: float) -> None:
        """Camera nằm trước tâm xe ``eye`` mét, nhìn lệch khỏi mũi xe ``turn`` radian (đuôi xe: nửa vòng)."""
        self.eye, self.turn = eye, turn

    def place(self, angle: float, lateral: float, distance: float) -> None:
        """Đưa xe về chỗ cũ rồi đặt vật sao cho camera phải đo ra góc (độ), lệch ngang và khoảng cách (mm) này."""
        a, d, q = math.radians(angle), distance / 1000.0, lateral / 1000.0
        x, y = d * math.cos(a) + q * math.sin(a) + self.eye, d * math.sin(a) - q * math.cos(a)
        c, s = math.cos(self.turn), math.sin(self.turn)      # camera nhìn ra phía đuôi thì vật cũng ở phía đó
        self.object_pose = (c * x - s * y, s * x + c * y, a + self.turn)
        self.car = dock.VirtualCar(self.turn)

    def _drive(self, period: float) -> float:
        """Chờ tới giờ chụp, cho xe chạy tới lúc đó; trả về giờ chụp."""
        if self.pace:
            time.sleep(max(0.0, self._due - time.monotonic()))
            self._due = time.monotonic() + period
        now = self.clock()
        self.car.run(now)
        return now


class DemoCamera(Demo, SyntheticCamera):
    """Camera ảo chiếu đúng vật đã khai báo."""

    def __init__(self, model, place: dict, pace: bool = True, fps: float = 10.0):
        super().__init__(boxes=[], mount=(0.0, 0.30, 10.0), fps=fps)
        self.name, self.pace = "Camera ảo", pace
        self.show(model)
        self.place(**place)

    def aim(self, eye: float, turn: float) -> None:
        super().aim(eye, turn)
        self.cam_x, self.T_base_optical = eye, camera_mount(eye, self.cam_h, self.cam_pitch)

    def _cover(self, depth: np.ndarray) -> None:
        c, (x, y, yaw), here = self.camera, self.object_pose, self.robot_pose
        T_world_optical = T_from_xyz_yaw(here[0], here[1], 0.0, here[2]) @ self.T_base_optical
        X, Y, Z = transform_points(inv_T(T_world_optical) @ T_from_xyz_yaw(x, y, 0.0, yaw), self.dots).T
        u, v = c.fx * X / Z + c.cx, c.fy * Y / Z + c.cy
        Z = Z + self.rng.normal(0.0, 0.0015 * Z ** 2)
        r = math.ceil(0.5 * self.gap * c.fx / max(float(Z.min()), 0.2))   # mỗi điểm phủ (2r+1)² điểm ảnh cho kín bề mặt
        depth[depth == 0] = np.inf
        for du in range(-r, r + 1):
            for dv in range(-r, r + 1):
                i, j = np.rint(v + dv).astype(int), np.rint(u + du).astype(int)
                k = (Z > 0.2) & (i >= 0) & (i < c.height) & (j >= 0) & (j < c.width)
                np.minimum.at(depth, (i[k], j[k]), Z[k])
        depth[~np.isfinite(depth)] = 0.0

    def read(self, timeout: float = 2.0):
        now = self._drive(1.0 / self.fps)
        self.robot_pose = self.car.seen
        frame = super().read(timeout)
        if self.dots is not None:
            self._cover(frame.depth)
        frame.stamp = now
        return frame


class DemoLidar(Demo, SyntheticLidar):
    """Lidar ảo quét đúng vật đã khai báo, đặt trong căn phòng trống."""

    def __init__(self, kind: str, model, place: dict, pace: bool = True):
        super().__init__(kind, mount=replace(MOUNTS[kind], x=0.0))
        self.name, self.pace = dict(SETTINGS["camera"][0].choices)["lidar-" + kind].split(" (")[0], pace
        if not self.model.planar:                          # chỉ dựng phía trước xe: các tia khác không giúp gì
            full, turn = self.model.azimuth_range, min(180.0, self.model.azimuth_range)
            self.beams = replace(self.model, azimuth_range=turn, rays=round(self.model.rays * turn / full))
        self.show(model)
        self.place(**place)

    def aim(self, eye: float, turn: float) -> None:
        super().aim(eye, turn)
        self.mount = replace(self.mount, x=eye)

    def read(self, timeout: float = 2.0):
        now = self._drive(0.1)
        self.path = self.car.path if self.turn or any(self.car.pose) else None    # đứng yên thì vòng quét không méo
        return super().read(timeout, stamp=now)


class Settings(dict):
    """Các cài đặt, lưu ở ``settings.json``. Phần nào hỏng hoặc thiếu thì dùng mặc định."""

    def __init__(self, data_dir):
        self.path = Path(data_dir) / "settings.json"
        try:
            saved = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            saved = {}
        super().__init__(object="")
        if isinstance(saved, dict):
            self["object"] = str(saved.get("object", ""))
        for section, fields in SETTINGS.items():
            self[section] = {f.key: f.default for f in fields}
            try:
                self[section] = self.check(section, saved[section])
            except (DeclarationError, KeyError, TypeError, AttributeError):
                pass

    def check(self, section: str, values: dict) -> dict:
        if section not in SETTINGS:
            raise DeclarationError(f"Không có phần cài đặt {section!r}")
        return {f.key: f.read(values.get(f.key, self[section][f.key])) for f in SETTINGS[section]}

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self, ensure_ascii=False, indent=2), encoding="utf-8")


class Engine:
    clock = staticmethod(time.monotonic)

    def __init__(self, data_dir, pace: bool = True, local=LOCAL):
        """``pace=False``: không chờ giữa các vòng (kiểm thử). ``local``: những loại camera đọc được ngay trên máy
        này; rỗng thì chỉ nhận hình gửi tới."""
        self.store, self.settings, self.local = ObjectStore(data_dir), Settings(data_dir), tuple(local)
        self.remote, self.open_camera, self.pace = RemoteCamera(), open_local_camera, pace
        self.camera = self.pipe = self.links = self.spec = self.model = self.frame = None
        self.lidar = None                                  # ``LidarModel`` đang dùng; None: camera
        self._lock = threading.RLock()
        self._new = threading.Condition(self._lock)
        self._stop, self._thread = threading.Event(), None
        self._todo = {"object", "links"}                   # việc luồng đo phải làm trước khung kế tiếp
        self._floor = None                                 # (roll, pitch, độ cao) tính từ sàn
        self._off_level = 0
        self._frames = deque(maxlen=40)
        self._scan = self._check = None
        self._dock = self._driving = None                  # lượt vào vật đang chạy hoặc vừa xong; lượt bộ đo đang lái
        self.plan = None                                   # cách vào vật đang đo
        self._odom = OdomBuffer()                          # xe đã đi tới đâu, theo hướng camera nhìn
        self._called = ("", -math.inf)                     # lệnh gọi gần nhất của robot, và lúc nhận
        self._log = check.CheckLog(data_dir)
        self._seq, self._last = 0, None
        self._state, self._picture = {}, (0, b"")
        self._link_error = ""
        self._publish("STARTING")

    # ------------------------------------------------------------------ gọi từ giao diện
    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="do", daemon=True)
        self._thread.start()

    def close(self) -> None:
        """Dừng đo và báo robot dừng."""
        self._end_dock("Ứng dụng vừa tắt")
        self._stop.set()
        if self._thread:
            self._thread.join(5.0)
        with self._lock:
            self._close_camera()
            self._close_links()

    def state(self) -> dict:
        with self._lock:
            return self._state

    def wait(self, after: int, timeout: float) -> dict | None:
        """Trạng thái mới hơn ``after``; None nếu hết giờ chờ."""
        with self._new:
            return self._state if self._new.wait_for(lambda: self._seq > after, timeout) else None

    def pose(self) -> dict:
        """Kết quả mới nhất cho robot tự hỏi; quá 0,5 giây không có khung mới thì ``ok`` = false."""
        with self._lock:
            out, stamp = dict(self._last[0]), self._last[1]
        age = self.clock() - stamp
        if age > 0.5 and (out["ok"] or "v" in out):
            still = {"v": 0.0, "w": 0.0, "dock": out["dock"]} if "dock" in out else {}
            out = {"seq": out["seq"], "ok": False, "status": "STALE", **still}
        return {**out, "age": round(max(age, 0.0), 3)}

    def picture(self) -> bytes:
        """Ảnh PNG của khung hoặc vòng quét mới nhất (rỗng khi chưa có camera)."""
        with self._lock:
            frame, seq = self.frame, self._seq
            if frame is None or self._picture[0] == seq:
                return self._picture[1] if frame is not None else b""
        data = picture.png(frame.rgb())
        self._picture = (seq, data)
        return data

    def recording(self) -> bytes:
        """Vài giây cuối, dạng .npz, mở lại được bằng ``live --camera replay`` (lidar: ``live --lidar ... --file``)."""
        with self._lock:
            frames = list(self._frames)
        if not frames:
            raise DeclarationError("Chưa có khung hình nào để ghi")
        out = io.BytesIO()
        (save_scans if isinstance(frames[0], LidarFrame) else save_recording)(out, frames)
        return out.getvalue()

    def backup(self, file) -> None:
        """Ghi cả thư mục dữ liệu (vật, cài đặt, các lần đo kiểm kèm hình) thành một file .zip."""
        root = self.settings.path.parent
        with zipfile.ZipFile(file, "w") as z:              # hình đã nén sẵn, nén nữa chỉ tốn thời gian
            for path in sorted(p for p in root.rglob("*") if p.is_file() and p.suffix != ".zip"):
                with suppress(FileNotFoundError):          # vừa bị xóa trong lúc đang gói
                    z.write(path, path.relative_to(root).as_posix())

    def update(self, section: str, values: dict) -> dict:
        with self._lock:
            new = self.settings.check(section, values)
            if section == "mount" and self._floor and self.settings["mount"]["auto"] and not new["auto"]:
                roll, pitch, height = self._floor             # bỏ tự tính: các ô mang số đang dùng, không phải mặc định
                now = {"height": round(1000 * height, 1), "pitch": round(math.degrees(pitch), 2),
                       "roll": round(math.degrees(roll), 2)}
                new = self.settings.check(section, {**now, **values})
            changed = {k for k, v in new.items() if v != self.settings[section][k]}
            self.settings[section] = new
            self.settings.save()
            if section in ("demo", "mount", "robot"):
                self._set_demo()
            if section == "demo":                          # xe ảo vừa được đưa về chỗ cũ
                self._end_dock("Xe được đưa ra ngoài")
            if changed:
                if section != "output":
                    self._end_check()
                if section not in ("output", "demo"):
                    self._end_dock()
                self._todo |= {"camera": {"camera"}, "mount": {"level", "pipe"}, "robot": {"pipe"},
                               "output": {"links"}}.get(section, set())
            return new

    def _set_demo(self) -> None:
        """Đặt lại xe ảo, camera trên nó, và vật, theo cài đặt."""
        if isinstance(self.camera, Demo):
            self.camera.aim(self.settings["mount"]["x"] / 1000, self._turn)
            self.camera.place(**self.settings["demo"])
            self._odom = OdomBuffer()                      # xe ảo mới, odometry đếm lại từ 0

    @property
    def _turn(self) -> float:
        """Phía xe vào vật lệch khỏi mũi xe thật bao nhiêu (radian). Trong ứng dụng, phía đó luôn là phía trước."""
        return math.pi if self.settings["robot"]["side"] == "back" else 0.0

    def select(self, key: str) -> None:
        with self._lock:
            spec = self.store.get(key) or self.store.find(key)
            if spec is None:
                raise DeclarationError("Không có vật này trong danh sách")
            objects.build(spec, self.store.file(spec["id"]))         # hỏng thì báo ngay, giữ vật đang đo
            self.settings["object"] = spec["id"]
            self.settings.save()
            self._end_check()
            self._end_dock()
            self._todo.add("object")

    def save_object(self, spec: dict, file: tuple | None = None) -> dict:
        """Lưu khai báo; ``file`` = (đuôi, dữ liệu) khi kèm bản vẽ CAD. Dựng thử trước, sai thì không lưu."""
        with self._lock:
            spec = self.store.save(spec, file)
            if spec["id"] == self.selected:
                self._end_check()
                self._end_dock()
                self._todo.add("object")
            return spec

    def delete_object(self, key: str) -> None:
        with self._lock:
            if len(self.store.all()) <= 1:
                raise DeclarationError("Phải còn ít nhất một vật")
            self.store.delete(key)
            self._end_check()
            self._end_dock()
            self._todo.add("object")

    def zero(self) -> None:
        """Xe đang đứng ngay ngắn, đúng tâm vật: tính lại camera xoay và lệch bao nhiêu trên xe.

        Sửa vị trí lắp camera chứ không trừ thẳng vào số đo, nên sau đó đúng ở mọi khoảng cách.
        """
        # Chỉ tính những hình chụp SAU khi bấm: người ta vừa kê lại vật xong là bấm ngay.
        seen = [p for p in self._collect(ZERO_FRAMES, 60.0)["poses"] if p is not None]
        if len(seen) < ZERO_FRAMES / 2:
            raise DeclarationError("Chưa đo được vật nên chưa đặt mốc 0 được")
        early, late = np.median(seen[:len(seen) // 2], axis=0), np.median(seen[len(seen) // 2:], axis=0)
        if abs(math.degrees(late[2] - early[2])) > 0.5 or np.abs(late[:2] - early[:2]).max() > 0.010:
            raise DeclarationError("Vật hoặc camera đang xê dịch, hoặc vật ở quá xa nên số đo còn nhảy: giữ yên, để vật "
                                   "cách khoảng 1,2 m rồi bấm lại")
        with self._lock:
            m = self.settings["mount"]
            T_cam_base = inv_T(T_from_xyz_yaw(m["x"] / 1000, m["y"] / 1000, 0.0, math.radians(m["yaw"])))
            x, y, yaw = np.median(seen, axis=0)                  # trong hệ của xe góc vật không bao giờ gần ±180°
            x, y, yaw = pose2d(T_cam_base @ T_from_xyz_yaw(x + m["x"] / 1000, y, 0.0, yaw))
            offset = math.sin(yaw) * x - math.cos(yaw) * y       # tâm vật nằm lệch bao nhiêu sau khi xoay
            self._move_camera(yaw=round(math.degrees(-yaw), 2), y=round(1000 * offset, 1))

    def clear_zero(self) -> None:
        with self._lock:
            self._move_camera(yaw=0.0, y=0.0)

    def _move_camera(self, **values) -> None:
        self.settings["mount"] = self.settings.check("mount", {**self.settings["mount"], **values})
        self.settings.save()
        self._end_check()
        self._end_dock()
        self._todo.add("pipe")

    def scan(self, name: str, timeout: float = 30.0) -> dict:
        """Quét vật đang ở giữa hình thành một khai báo mới; chờ tới khi xong."""
        with self._lock:
            if self.lidar is not None:
                raise DeclarationError("Điểm của lidar quá thưa để quét vật: khai báo bằng kích thước hoặc bản vẽ CAD, "
                                       "hoặc quét bằng camera")
            if self._scan is not None:
                raise DeclarationError("Đang quét, chờ một chút")
            self._refuse_while_docking()
            job = self._scan = {"name": name, "frames": [], "done": threading.Event(), "result": None}
        if self._thread is None:
            while not job["done"].is_set():
                self.step()
        elif not job["done"].wait(timeout):
            with self._lock:
                self._scan = None
            raise DeclarationError("Chưa quét được: camera không gửi hình")
        if isinstance(job["result"], Exception):
            raise job["result"]
        return job["result"]

    # ------------------------------------------------------------------ đo kiểm bằng thước
    def check(self, ruler: dict, frames: int = check.FRAMES, timeout: float = 60.0) -> dict:
        """Đo ``frames`` khung hình liền nhau rồi so với số đo bằng thước (xem ``check.truth``); chờ tới khi xong."""
        with self._lock:
            self._can_collect()
            true = check.truth(ruler, 1000 * float(self.model.size[0]))
            row = {"time": str(ruler.get("time") or time.strftime("%Y-%m-%d %H:%M:%S"))[:19], "object": self.spec["name"],
                   "camera": self.camera.name, "note": str(ruler.get("note") or "").strip()[:200], "spec": self.spec}
        job = self._collect(frames, timeout)
        kept = self._log.keep(job["pictures"])             # nén hình mất nửa giây: ở ngoài khóa để luồng đo khỏi chờ
        with self._lock:
            return self._log.add({**kept, **row, "mount": job["mount"], **check.summarize(job["poses"], true)})

    def _can_collect(self) -> None:
        if self._check is not None:
            raise DeclarationError("Đang đo, chờ một chút")
        self._refuse_while_docking()
        if self.frame is None:
            raise DeclarationError(f"{self._state['title']}: chưa đo được")

    def _collect(self, frames: int, timeout: float) -> dict:
        """Gom vị trí của vật ở ``frames`` khung hình sắp tới; chờ tới khi đủ."""
        with self._lock:
            self._can_collect()
            job = self._check = {"poses": [], "frames": frames, "done": threading.Event(), "error": "", "pictures": [],
                                 "every": max(1, frames // check.KEEP), "mount": None}
        end = time.monotonic() + timeout
        while self._thread is None and not job["done"].is_set() and time.monotonic() < end:
            self.step()
        if not job["done"].wait(max(0.0, end - time.monotonic())):
            self._end_check("Đo quá lâu mà chưa đủ khung hình: xem lại camera")
        if job["error"]:
            raise DeclarationError(job["error"])
        return job

    def checks(self) -> dict:
        """Các lần đo kiểm, cũ trước mới sau, kèm bề rộng (mm) của vật đang đo."""
        with self._lock:
            rows, width = self._log.all(), round(1000 * float(self.model.size[0]), 1) if self.model else None
        return {"rows": rows, "overview": check.overview(rows), "width_mm": width}

    def remove_check(self, key: str = "") -> None:
        """Bỏ một lần đo khỏi bảng; không nói lần nào thì bỏ hết."""
        with self._lock:
            self._log.remove(key) if key else self._log.clear()

    def _end_check(self, error: str = "Vật, camera hoặc cài đặt vừa đổi giữa lúc đo: lần đo này bỏ, hãy đo lại") -> None:
        with self._lock:
            job, self._check = self._check, None
            if job is not None:
                job["error"] = error
                job["done"].set()

    # ------------------------------------------------------------------ gọi mã vật, xe tự vào
    def dock(self, code: str) -> dict:
        """Cho xe vào vật mang mã ``code``. Trả về cách vào; diễn biến xem ở ``state()["dock"]``."""
        code = str(code or "").strip().upper()
        with self._lock:
            run, spec = self._dock, self.store.find(code)
            if spec is None:
                raise DeclarationError(f"Không có vật nào mang mã {code[:20]}" if code else "Thiếu mã của vật cần vào")
            if run is not None and not run.over and run.code == code:
                return run.plan.view()
            plan = self.plan_for(spec, objects.build(spec, self.store.file(spec["id"])))
            why = self._why_not(plan, self._state["title"])
            if why:
                raise DeclarationError(why)
            if spec["id"] != self.selected:
                self.select(spec["id"])
            self._end_check()
            self._end_dock()
            if isinstance(self.camera, Demo):              # xe thật thì bộ dẫn đường đã đưa tới đây
                far = next(f for f in SETTINGS["demo"] if f.key == "distance")
                away = -1000 * plan.start - self.settings["mount"]["x"]
                self.settings["demo"] = {**self.settings["demo"], far.key: min(max(away, far.lo), far.hi)}
                self._set_demo()
            self._dock = dock.Run(spec, plan, self.settings["robot"])
            self._todo.add("pipe")                         # bỏ những gì đã đo trước đó: từ đây vị trí tính theo odometry
            return plan.view()

    def plan_for(self, spec: dict, model):
        """Xe vào vật này ra sao, với số đo của xe và chỗ gắn camera đang khai."""
        x = self.settings["mount"]["x"]
        plan = dock.plan(spec, model, self.settings["robot"], x / 1000)
        if (x == 0 and self.camera is not None and not isinstance(self.camera, Demo)
                and not any("Nằm trước tâm xe" in n for n in plan.notes)):
            plan = replace(plan, notes=(*plan.notes, "Camera đang khai nằm ngay tâm xe. Không phải vậy thì vào Cài đặt sửa ô "
                                                     "Nằm trước tâm xe, nếu không xe dừng sai chỗ"))
        return plan

    def _why_not(self, plan, title: str) -> str:
        """Vì sao lúc này chưa cho xe vào vật được; rỗng: cho được."""
        if self._check is not None or self._scan is not None:
            return "Đang đo, chờ một chút"
        if plan.problems:
            return plan.problems[0]
        if self.frame is None or self.pipe is None:
            return f"{title}: chưa cho xe vào được"
        if isinstance(self.camera, Demo):
            return ""
        if not self.settings["robot"]["ready"]:
            return "Chưa xác nhận số đo của xe: vào Cài đặt, phần Xe, nhập cho đúng rồi đánh dấu ô đầu tiên"
        if plan.needs_odom and self._odom.at(self.clock()) is None:
            return ("Xe chưa gửi odometry. Đoạn cuối camera quá gần nên không còn thấy vật, xe phải tự biết mình đã đi bao "
                    "xa: gửi dòng $ODOM qua cổng nối tiếp, hoặc JSON qua cổng UDP khai trong Cài đặt")
        return ""

    def halt(self, why: str = "Đã dừng theo lệnh") -> None:
        """Dừng lượt đang chạy; xe đứng lại từ gói kế tiếp."""
        with self._lock:
            if self._dock is not None and not self._dock.over:
                self._end_dock(why)

    def _end_dock(self, why: str = "Vật, camera hoặc cài đặt vừa đổi nên xe dừng lại", failed: bool = False,
                  forget: bool = True) -> None:
        with self._lock:
            run = self._dock
            if run is None:
                return
            if run.over:
                self._dock = None if forget else run
                return
            (run.fail if failed else run.stop)(why)
            self._todo.add("pipe")

    def _refuse_while_docking(self) -> None:
        if self._dock is not None and not self._dock.over:
            raise DeclarationError("Xe đang vào vật: chờ xong, hoặc dừng xe trước")

    def _listen(self) -> None:
        """Nghe odometry và lệnh gọi của robot."""
        heard, calls = [], []
        if self.links is not None:
            try:
                heard, calls = self.links.read_odom(self.clock()), self.links.take_calls()
            except OSError as ex:
                self._link_error = f"Không nghe được robot: {ex}"
        if isinstance(self.camera, Demo):
            self.camera.car.run(self.clock())
            heard = self.camera.car.read_odom()
        for t, x, y, yaw in heard:
            self._odom.add(t, x, y, yaw + self._turn)
        for code in calls:
            last, self._called = self._called, (code, self.clock())
            if code == last[0] and self._called[1] - last[1] < 1.0:
                continue                                   # robot gửi lặp cho chắc: vẫn là lần gọi đó
            try:
                self.dock(code) if code else self.halt("Đã dừng theo lệnh của robot")
            except DeclarationError as ex:
                self._end_dock(str(ex))
                self._dock = dock.Refusal(code[:8], str(ex))

    # ------------------------------------------------------------------ luồng đo
    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.step()
            except Exception as ex:  # noqa: BLE001 - luồng đo không được chết: báo lỗi rồi thử lại
                self._publish("NO_CAMERA", f"Lỗi khi đo: {type(ex).__name__}: {ex}")
                self._stop.wait(1.0)

    def step(self) -> None:
        """Một vòng: lấy một khung hình, đo, công bố kết quả."""
        with self._lock:
            todo, self._todo = self._todo, set()
        if "links" in todo:
            self._open_links()
        if "object" in todo:
            self._load_object()
        if "camera" in todo:
            self._close_camera()
        if "level" in todo:
            self._floor = None
        if self.camera is None and not self._find_camera():
            self._listen()
            return
        try:
            frame = self.camera.read(2.0)
        except CameraError as ex:
            self._close_camera()
            self._publish("NO_CAMERA", str(ex))
            return
        if frame is None:                                  # hết file phát lại: mở lại từ đầu
            self._close_camera()
            return
        self._listen()
        self._measure(frame, rebuild=bool(todo & {"object", "pipe"}))
        if self._scan is not None:
            self._scan_frame(frame)

    @property
    def selected(self) -> str:
        """Mã vật đang đo."""
        key = self.settings["object"]
        return key if self.store.get(key) else self.store.all()[0]["id"]

    def _load_object(self) -> None:
        first, self.plan = self.selected, None
        self._publish("PREPARING")
        for spec in sorted(self.store.all(), key=lambda s: s["id"] != first):
            try:
                model = objects.build(spec, self.store.file(spec["id"]))
                model.template                               # dựng ngay bây giờ, đừng để tới lúc đang đo
            except (DeclarationError, ValueError, OSError):  # file kèm theo bị xóa: dùng vật khác trong danh sách
                continue
            self.spec, self.model = spec, model
            break
        if isinstance(self.camera, Demo):
            self.camera.show(self.model)

    def _find_camera(self) -> bool:
        kind, serial = self.settings["camera"]["kind"], self.settings["camera"]["serial"]
        options = {"serial": serial} if serial else {}
        reason = ""
        if kind == "synthetic":
            self.camera = DemoCamera(self.model, self.settings["demo"], self.pace)
            self.camera.clock = lambda: self.clock()
        elif kind.startswith("lidar-"):
            self.camera = DemoLidar(kind[6:], self.model, self.settings["demo"], self.pace)
            self.camera.clock = lambda: self.clock()
        elif kind == "remote" or not self.local or (kind == "auto" and self.remote.alive):
            self.camera = self.remote
        else:
            try:
                self.camera = open_first(self.local if kind == "auto" else (kind,), self.open_camera, **options)
            except CameraError as ex:
                reason = str(ex)
        self._floor = None
        self._frames.clear()
        self._odom = OdomBuffer()
        if self.camera is not None:
            self._set_demo()
            return True
        self._publish("NO_CAMERA", reason)
        if self.pace:                                      # thử lại sau 2 giây, sớm hơn nếu có hình từ xa
            for _ in range(20):
                if self._stop.wait(0.1) or self._todo or (kind == "auto" and self.remote.alive):
                    break
        return False

    def _close_camera(self) -> None:
        self._end_check("Camera ngừng gửi hình giữa chừng: lần đo này bỏ, hãy đo lại")
        self._end_dock("Camera ngừng gửi hình nên xe dừng lại", failed=True, forget=False)
        if self.camera is not None and self.camera is not self.remote:
            try:
                self.camera.close()
            except Exception:  # noqa: BLE001 - camera vừa bị rút thì đóng cũng lỗi
                pass
        self.camera = self.frame = self.pipe = None

    # ------------------------------------------------------------------ đo một khung
    def _mount(self) -> Mount:
        m = self.settings["mount"]
        roll, pitch, height = (math.radians(m["roll"]), math.radians(m["pitch"]), m["height"] / 1000)
        if self.lidar is not None and self.lidar.planar:   # gắn nằm ngang, chỉ cần biết độ cao
            roll = pitch = 0.0
            height = self.camera.mount.z if m["auto"] else height
        elif m["auto"]:
            roll, pitch, height = self._floor
        return Mount(m["x"] / 1000, m["y"] / 1000, height, math.degrees(roll), math.degrees(pitch), m["yaw"])

    def _level(self, frame, det=None) -> bool:
        """Tìm lại mặt sàn khi chưa có, hoặc khi camera đã bị dời khỏi chỗ cũ. True: vị trí lắp đã đổi."""
        if not self.settings["mount"]["auto"]:
            return False
        if self._floor is not None and det is not None:
            f = det.floor
            off = not f["fresh"] or f["tilt_deg"] > 1.0 or abs(f["dz"]) > 0.012
            self._off_level = self._off_level + 1 if off else 0
            if self._off_level < 2:
                return False
        self._off_level = 0
        P = finite_points(frame.cloud(2).reshape(-1, 3))
        floor = find_floor(P @ R_LINK_FROM_OPTICAL.T) if len(P) > 500 else None
        if floor is None:
            return False
        old, self._floor = self._floor, floor
        return old is None or max(abs(floor[0] - old[0]), abs(floor[1] - old[1])) > 0.004 or abs(floor[2] - old[2]) > 0.004

    def _measure(self, frame, rebuild: bool) -> None:
        t0, auto = time.perf_counter(), self.settings["mount"]["auto"]
        if self.camera.model is not self.lidar:            # vừa đổi giữa camera và lidar
            self.lidar, self._floor, self.pipe = self.camera.model, None, None
            self._frames.clear()
        self._frames.append(frame)
        why = ""
        if self.lidar is not None and self.lidar.planar:
            why = "NO_HEIGHT" if auto and not isinstance(self.camera, Demo) else ""
        elif self._floor is None and auto and not self._level(frame):
            why = "NO_FLOOR"
        if why:
            self._cannot_measure(why, "", frame)
            return
        try:
            if self.pipe is None or rebuild:
                self._build_pipe()
            run = self._active()
            there = self._odom.at(frame.stamp) if run else None
            det = self.pipe.update(frame, there if self.lidar is None or there is None else self._odom)
            if run is None and self._level(frame, det):    # camera vừa bị dời: đo lại khung này
                self._build_pipe()
                det = self.pipe.update(frame)
        except ValueError as ex:                           # lidar 2D quét ngang qua phía trên vật
            if self.pipe is not None:
                raise
            self._cannot_measure("SETUP_ERROR", str(ex), frame)
            return
        if run is not None:
            self._listen()                                 # trong lúc đo xe vẫn chạy: hỏi lại nó đang ở đâu
            run = self._active()
        if run is None:
            fix, speed = self.pipe.coordinates(), (0.0, 0.0)
        else:
            now = self.clock()
            here = self._odom.at(now)
            fix = self.pipe.coordinates(here, now)
            speed = self._steer(run, now, fix, here)
        self._publish(det.status.value, det.message, self._view(frame), det, fix, 1000 * (time.perf_counter() - t0), speed)

    def _cannot_measure(self, why: str, detail: str, frame) -> None:
        self.pipe = None
        self._end_dock(f"{ADVICE[why][0]} nên không vào được", failed=True, forget=False)
        self._publish(why, detail, self._view(frame))

    def _active(self):
        """Lượt vào vật mà bộ đo hiện tại được dựng cho nó; None: đang đo thường, hoặc lượt đó vừa bị dừng."""
        run = self._driving
        return run if run is not None and run is self._dock and not run.over else None

    def _steer(self, run, now: float, fix, here) -> tuple:
        v, w = run.step(now, fix, here)
        if run.over:                                       # về đo thường: bỏ vị trí đang giữ theo odometry
            self._todo.add("pipe")
        return (v, w) if fix is not None else (0.0, 0.0)

    def _build_pipe(self) -> None:
        t = self.model.template
        with self._lock:
            run = self._dock
            self._driving = run if run is not None and not run.over and run.code == self.spec["code"] else None
        self.plan = self.plan_for(self.spec, self.model)
        options = {"goal": (self.plan.goal, 0.0, 0.0), "staging": -self.plan.start,
                   "hold": dock.HOLD if self._driving else 1.0, "params": EstimatorParams.for_object(t)}
        self.pipe = None
        self.pipe = (DockingPipeline(t, self._mount(), **options) if self.lidar is None
                     else LidarPipeline(t, self.lidar, self._mount(), **options))

    def _view(self, frame):
        """Hình để hiện lên màn hình; lidar: cả đám mây đang dùng để đo."""
        if self.lidar is None:
            return picture.DepthPicture(frame)
        if self.pipe is None:                              # chưa biết lidar gắn ở đâu: vẽ như gắn ngang, cao 30 cm
            return picture.CloudPicture(frame, Mount(0.0, 0.0, 0.3, 0.0, 0.0, self.settings["mount"]["yaw"]))
        return picture.CloudPicture(self.pipe.cloud, self._mount(), float(self.model.size[2]))

    def _scan_frame(self, frame) -> None:
        job = self._scan
        job["frames"].append(frame)
        if len(job["frames"]) < scan.FRAMES:
            return
        try:
            known = self._floor or not self.settings["mount"]["auto"]
            mount = replace(self._mount(), x=0.0, y=0.0, yaw_deg=0.0) if known else None
            template = scan.scan(job["frames"], mount, job["name"])
            with self._lock:
                job["result"] = self.store.save_scan(job["name"], template)
        except Exception as ex:  # noqa: BLE001 - trả lỗi về cho người bấm quét
            job["result"] = ex if isinstance(ex, DeclarationError) else DeclarationError(f"Quét không được: {ex}")
        self._scan = None
        job["done"].set()

    # ------------------------------------------------------------------ công bố kết quả
    def _publish(self, status: str, detail: str = "", view=None, det=None, fix=None, ms: float = 0.0,
                 speed: tuple = (0.0, 0.0)) -> None:
        title, advice = ADVICE.get(status, ("Đang đo", ""))
        if status == "NO_CAMERA":
            advice = advice if self.local else NO_CAMERA_IN_DOCKER
        elif self.lidar is not None:
            title, advice, detail = (s.replace("camera", "lidar").replace("Camera", "Lidar")
                                     for s in (title, advice, detail))
        advice = advice or detail
        now = self.clock()
        with self._lock:
            run, job = self._dock, self._check
            task = run.view() if run is not None else None
            if task is not None and (task["running"] or task["state"] == "DOCKED" and fix is None):
                title, advice = task["title"], ""          # lời khuyên khi đo thường không hợp lúc xe đang chạy
            if job is not None and view is not None:
                if self.lidar is None and len(job["poses"]) % job["every"] == 0:
                    job["pictures"].append(self._frames[-1])
                job["poses"].append(None if fix is None or status != Status.OK.value
                                    else check.from_camera(fix.object, self.settings["mount"]["x"] / 1000))
                if len(job["poses"]) >= job["frames"]:
                    self._check = None
                    job["mount"] = asdict(self._mount()) if self.pipe is not None else None
                    job["done"].set()
        gaps = np.diff([f.stamp for f in list(self._frames)[-10:]])
        fps = 1 / max(float(np.median(gaps)), 1e-3) if len(gaps) else 0.0
        shown = self.frame if status == "PREPARING" else view                  # đang dựng vật mới: giữ hình đang có
        mount, car = self.settings["mount"], self.settings["robot"]
        state = {
            "status": status, "title": title, "message": advice, "detail": detail, "pose": None, "outline": [],
            "camera": {"ok": shown is not None, "name": self.camera.name if self.camera else "",
                       "demo": dict(self.settings["demo"]) if isinstance(self.camera, Demo) else None,
                       "fps": round(fps, 1), "size": list(shown.size) if shown is not None else [0, 0],
                       "lidar": next((k for k, m in MODELS.items() if m is self.lidar), ""),
                       "points": len(self._frames[-1].points) if self.lidar and self._frames else 0},
            "object": {k: self.spec[k] for k in ("id", "name", "code")} if self.model else None,
            "plan": {**self.plan.view(), "blocked": self._why_not(self.plan, title)} if self.plan is not None else None,
            "robot": dock.shape(car) if car["ready"] or isinstance(self.camera, Demo) else [],      # chưa biết cỡ xe thật
            "dock": task,
            "mount": {"auto": mount["auto"], "zeroed": bool(mount["yaw"] or mount["y"]), "x_mm": mount["x"]},
            "ms": round(ms, 1), "link_error": self._link_error, "scanning": self._scan is not None,
            "checking": None if job is None else {"done": len(job["poses"]), "frames": job["frames"]}}
        robot = {"ok": False, "status": status}
        if self.pipe is not None and view is not None:
            m = self._mount()
            state["mount"].update(height_mm=round(1000 * m.z), pitch_deg=round(m.pitch_deg, 1),
                                  roll_deg=round(m.roll_deg, 1))
            state["top"] = self._top_view(fix or (run.fix if task is not None and task["state"] == "DOCKED" else None))
        back = self._turn != 0.0
        if fix is not None:
            face = fix.error.remaining - self.plan.goal
            pose = {"angle_deg": round(math.degrees(fix.object[2]), 2), "lateral_mm": round(1000 * fix.error.lateral, 1),
                    "distance_mm": round(1000 * face, 1)}
            state["pose"] = pose
            if det is not None and det.status == Status.OK:
                state["outline"] = self._outline(view, det)
                state["quality"] = {k: round(float(det.quality[k]), 4) for k in ("coverage", "rmse")}
            fix = dock.turned(fix) if back else fix
            robot = {**json.loads(protocol.encode_json(self._seq + 1, fix, status)), **pose}
            del robot["v"], robot["w"]                     # không ai gọi vào vật thì chỉ đo, không ra lệnh tốc độ
        if task is not None:
            speed = (-speed[0] if back else speed[0], speed[1]) if task["running"] else (0.0, 0.0)
            robot.update(v=round(speed[0] + 0.0, 4), w=round(speed[1] + 0.0, 4), dock=task)
            state["dock"] = {**task, "v": robot["v"], "w": robot["w"]}
        if isinstance(self.camera, Demo):
            self.camera.car.command = (robot.get("v", 0.0), robot.get("w", 0.0))
        with self._new:
            self._seq += 1
            state["seq"] = robot["seq"] = self._seq
            self._state, self.frame = state, shown
            self._last = (robot, view.stamp if view is not None else now)
            self._new.notify_all()
        self._send(robot, fix)

    def _top_view(self, fix) -> dict:
        """Hình chiếu bằng (mm, trong hệ của xe): các điểm thấy được, chân vật, vị trí camera hoặc lidar."""
        S = self.pipe.estimator.last_scene
        S = S[:: max(1, len(S) // 500), :2] if S is not None else np.zeros((0, 2))
        out = {"points": np.round(1000 * S).astype(int).ravel().tolist(),
               "camera": [round(1000 * v) for v in self.pipe.T_base_opt[:2, 3]], "object": []}
        if fix is not None:
            lo, hi = self.model.template.bounds
            T = T_from_xyz_yaw(fix.object[0], fix.object[1], 0.0, fix.object[2])
            C = np.array([(lo[0], hi[1], 0), (lo[0], lo[1], 0), (hi[0], lo[1], 0), (hi[0], hi[1], 0)])
            out["object"] = np.round(1000 * (C @ T[:3, :3].T + T[:3, 3])[:, :2]).astype(int).tolist()
        return out

    def _outline(self, view, det) -> list:
        est = self.pipe.estimator
        T = inv_T(self.pipe.T_est_opt) @ inv_T(est.leveling_T) @ det.T_base_obj
        return np.round(view.lines(T, self.model.outline), 4).reshape(-1, 4).tolist()

    # ------------------------------------------------------------------ đường ra robot
    def _open_links(self) -> None:
        self._close_links()
        o = self.settings["output"]
        self._link_error = ""
        if o["udp"] or o["serial"] or o["odom"]:
            try:
                self.links = Links(o["udp"], o["serial"], int(o["baud"]), int(o["odom"]))
            except Exception as ex:  # noqa: BLE001 - cổng sai, thiếu quyền, thiếu pyserial: vẫn đo tiếp
                self._link_error = f"Không mở được đường nối với robot: {ex}"

    def _send(self, robot: dict, fix) -> None:
        if self.links is not None:
            line = protocol.encode_line(robot["seq"], fix, robot.get("v", 0.0), robot.get("w", 0.0))
            task = robot.get("dock")
            if task is not None:
                line += protocol.encode_task(task["code"], task["state"], task["lift_mm"])
            try:
                self.links.send(line, json.dumps(robot))
                self._link_error = ""
            except OSError as ex:
                self._link_error = f"Không gửi được cho robot: {ex}"

    def _close_links(self) -> None:
        if self.links is not None:
            self._send({"seq": self._seq, "ok": False, "status": "STOPPED"}, None)
            self.links.close()
            self.links = None
