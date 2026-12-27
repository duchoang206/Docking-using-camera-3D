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
from ..core.pipeline import DockingPipeline
from ..tools.live import Links
from . import check, objects, picture, scan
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
        Field("x", "Nằm trước tâm xe", 0.0, -3000.0, 3000.0),
        Field("y", "Nằm bên trái tâm xe", 0.0, -1500.0, 1500.0),
        Field("yaw", "Xoay sang trái", 0.0, -180.0, 180.0, "°")),
    "output": (
        Field("udp", "Gửi UDP tới", "", type="address", hint="địa chỉ:cổng, ví dụ 192.168.1.50:5005"),
        Field("serial", "Cổng nối tiếp", "", type="text", hint="ví dụ COM5 hoặc /dev/ttyUSB0"),
        Field("baud", "Tốc độ cổng nối tiếp", 115200.0, 1200.0, 4000000.0, "baud"),
        Field("stop", "Xe dừng cách mặt vật", 350.0, 0.0, 3000.0, hint="tính từ tâm xe")),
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
    Status.DEGENERATE.value: ("Chưa đủ để tính góc", "Đưa cả mặt trước của vật vào hình."),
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
    """Phần chung của camera ảo và lidar ảo: chạy theo giờ thật, đổi được vật và chỗ đứng trong lúc chạy."""
    pace, _due = True, 0.0

    def show(self, model) -> None:
        """Vật ghép từ khối hộp thì chiếu khối hộp; vật quét và bản vẽ CAD thì dùng các điểm bề mặt."""
        self.boxes, self.dots = model.boxes, None
        if not model.boxes:
            self.dots = model.template.points
            self.gap = 1.5 * float(np.median(model.template.kdtree().query(self.dots[::20], k=2)[0][:, 1]))

    def place(self, angle: float, lateral: float, distance: float) -> None:
        """Đặt vật sao cho phép đo đúng phải ra góc (độ), lệch ngang và khoảng cách (mm) này."""
        a, d, q = math.radians(angle), distance / 1000.0, lateral / 1000.0
        self.object_pose = (d * math.cos(a) + q * math.sin(a), d * math.sin(a) - q * math.cos(a), a)

    def _in_time(self, frame, period: float):
        if self.pace:
            time.sleep(max(0.0, self._due - time.monotonic()))
            self._due = time.monotonic() + period
        frame.stamp = time.monotonic()
        return frame


class DemoCamera(Demo, SyntheticCamera):
    """Camera ảo chiếu đúng vật đã khai báo."""

    def __init__(self, model, place: dict, pace: bool = True, fps: float = 10.0):
        super().__init__(boxes=[], mount=(0.0, 0.30, 10.0), fps=fps)
        self.name, self.pace = "Camera ảo", pace
        self.show(model)
        self.place(**place)

    def _cover(self, depth: np.ndarray) -> None:
        c, (x, y, yaw) = self.camera, self.object_pose
        X, Y, Z = transform_points(inv_T(self.T_base_optical) @ T_from_xyz_yaw(x, y, 0.0, yaw), self.dots).T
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
        frame = super().read(timeout)
        if self.dots is not None:
            self._cover(frame.depth)
        return self._in_time(frame, 1.0 / self.fps)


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

    def read(self, timeout: float = 2.0):
        return self._in_time(super().read(timeout), 0.1)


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
        if out["ok"] and age > 0.5:
            out = {"seq": out["seq"], "ok": False, "status": "STALE"}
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
            if section == "demo" and isinstance(self.camera, Demo):
                self.camera.place(**new)
            if changed:
                if section != "output":
                    self._end_check()
                self._todo |= {"camera": {"camera"}, "mount": {"level", "pipe"}, "output": {"links", "pipe"}}.get(
                    section, set())
            return new

    def select(self, key: str) -> None:
        with self._lock:
            spec = self.store.get(key)
            if spec is None:
                raise DeclarationError("Không có vật này trong danh sách")
            objects.build(spec, self.store.file(key))        # hỏng thì báo ngay, giữ vật đang đo
            self.settings["object"] = key
            self.settings.save()
            self._end_check()
            self._todo.add("object")

    def save_object(self, spec: dict, file: tuple | None = None) -> dict:
        """Lưu khai báo; ``file`` = (đuôi, dữ liệu) khi kèm bản vẽ CAD. Dựng thử trước, sai thì không lưu."""
        with self._lock:
            spec = self.store.save(spec, file)
            if spec["id"] == self.selected:
                self._end_check()
                self._todo.add("object")
            return spec

    def delete_object(self, key: str) -> None:
        with self._lock:
            if len(self.store.all()) <= 1:
                raise DeclarationError("Phải còn ít nhất một vật")
            self.store.delete(key)
            self._end_check()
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
        self._todo.add("pipe")

    def scan(self, name: str, timeout: float = 30.0) -> dict:
        """Quét vật đang ở giữa hình thành một khai báo mới; chờ tới khi xong."""
        with self._lock:
            if self.lidar is not None:
                raise DeclarationError("Điểm của lidar quá thưa để quét vật: khai báo bằng kích thước hoặc bản vẽ CAD, "
                                       "hoặc quét bằng camera")
            if self._scan is not None:
                raise DeclarationError("Đang quét, chờ một chút")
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
        self._measure(frame, rebuild=bool(todo & {"object", "pipe"}))
        if self._scan is not None:
            self._scan_frame(frame)

    @property
    def selected(self) -> str:
        """Mã vật đang đo."""
        key = self.settings["object"]
        return key if self.store.get(key) else self.store.all()[0]["id"]

    def _load_object(self) -> None:
        first = self.selected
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
        elif kind.startswith("lidar-"):
            self.camera = DemoLidar(kind[6:], self.model, self.settings["demo"], self.pace)
        elif kind == "remote" or not self.local or (kind == "auto" and self.remote.alive):
            self.camera = self.remote
        else:
            try:
                self.camera = open_first(self.local if kind == "auto" else (kind,), self.open_camera, **options)
            except CameraError as ex:
                reason = str(ex)
        self._floor = None
        self._frames.clear()
        if self.camera is not None:
            return True
        self._publish("NO_CAMERA", reason)
        if self.pace:                                      # thử lại sau 2 giây, sớm hơn nếu có hình từ xa
            for _ in range(20):
                if self._stop.wait(0.1) or self._todo or (kind == "auto" and self.remote.alive):
                    break
        return False

    def _close_camera(self) -> None:
        self._end_check("Camera ngừng gửi hình giữa chừng: lần đo này bỏ, hãy đo lại")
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
            self.pipe = None
            self._publish(why, view=self._view(frame))
            return
        try:
            if self.pipe is None or rebuild:
                self._build_pipe()
            det = self.pipe.update(frame)
            if self._level(frame, det):                    # camera vừa bị dời: đo lại khung này
                self._build_pipe()
                det = self.pipe.update(frame)
        except ValueError as ex:                           # lidar 2D quét ngang qua phía trên vật
            if self.pipe is not None:
                raise
            self._publish("SETUP_ERROR", str(ex), self._view(frame))
            return
        fix = self.pipe.coordinates()
        self._publish(det.status.value, det.message, self._view(frame), det, fix, 1000 * (time.perf_counter() - t0))

    def _build_pipe(self) -> None:
        t, self.pipe = self.model.template, None
        options = {"goal": (-self.settings["output"]["stop"] / 1000, 0.0, 0.0), "params": EstimatorParams.for_object(t)}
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
    def _publish(self, status: str, detail: str = "", view=None, det=None, fix=None, ms: float = 0.0) -> None:
        title, advice = ADVICE.get(status, ("Đang đo", ""))
        if status == "NO_CAMERA":
            advice = advice if self.local else NO_CAMERA_IN_DOCKER
        elif self.lidar is not None:
            title, advice, detail = (s.replace("camera", "lidar").replace("Camera", "Lidar")
                                     for s in (title, advice, detail))
        advice = advice or detail
        now = self.clock()
        with self._lock:
            job = self._check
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
        mount = self.settings["mount"]
        state = {
            "status": status, "title": title, "message": advice, "detail": detail, "pose": None, "outline": [],
            "camera": {"ok": shown is not None, "name": self.camera.name if self.camera else "",
                       "demo": dict(self.settings["demo"]) if isinstance(self.camera, Demo) else None,
                       "fps": round(fps, 1), "size": list(shown.size) if shown is not None else [0, 0],
                       "lidar": next((k for k, m in MODELS.items() if m is self.lidar), ""),
                       "points": len(self._frames[-1].points) if self.lidar and self._frames else 0},
            "object": {"id": self.spec["id"], "name": self.spec["name"]} if self.model else None,
            "mount": {"auto": mount["auto"], "zeroed": bool(mount["yaw"] or mount["y"])},
            "ms": round(ms, 1), "link_error": self._link_error, "scanning": self._scan is not None,
            "checking": None if job is None else {"done": len(job["poses"]), "frames": job["frames"]}}
        robot = {"ok": False, "status": status}
        if self.pipe is not None and view is not None:
            m = self._mount()
            state["mount"].update(height_mm=round(1000 * m.z), pitch_deg=round(m.pitch_deg, 1),
                                  roll_deg=round(m.roll_deg, 1))
            state["top"] = self._top_view(fix)
        if fix is not None:
            face = fix.error.remaining + self.settings["output"]["stop"] / 1000
            pose = {"angle_deg": round(math.degrees(fix.object[2]), 2), "lateral_mm": round(1000 * fix.error.lateral, 1),
                    "distance_mm": round(1000 * face, 1)}
            state["pose"] = pose
            if det is not None and det.status == Status.OK:
                state["outline"] = self._outline(view, det)
                state["quality"] = {k: round(float(det.quality[k]), 4) for k in ("coverage", "rmse")}
            robot = {**json.loads(protocol.encode_json(self._seq + 1, fix, status)), **pose}
            del robot["v"], robot["w"]                     # ứng dụng chỉ đo, không ra lệnh tốc độ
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
        if o["udp"] or o["serial"]:
            try:
                self.links = Links(o["udp"], o["serial"], int(o["baud"]))
            except Exception as ex:  # noqa: BLE001 - cổng sai, thiếu quyền, thiếu pyserial: vẫn đo tiếp
                self._link_error = f"Không mở được đường gửi cho robot: {ex}"

    def _send(self, robot: dict, fix) -> None:
        if self.links is not None:
            try:
                self.links.send(protocol.encode_line(robot["seq"], fix), json.dumps(robot))
                self._link_error = ""
            except OSError as ex:
                self._link_error = f"Không gửi được cho robot: {ex}"

    def _close_links(self) -> None:
        if self.links is not None:
            self._send({"seq": self._seq, "ok": False, "status": "STOPPED"}, None)
            self.links.close()
            self.links = None
