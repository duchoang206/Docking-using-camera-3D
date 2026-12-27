"""Máy chủ web của ứng dụng: trang giao diện và các đường dẫn /api, chỉ dùng thư viện chuẩn.

GET  /api/stream            trạng thái đẩy liên tục (Server-Sent Events)
GET  /api/state             trạng thái mới nhất
GET  /api/pose              góc và tọa độ cho robot tự hỏi
GET  /api/picture.png       ảnh độ sâu của khung mới nhất
POST /api/dock              cho xe vào vật: {"code": "P1"}; dừng xe: {"stop": true}. Tốc độ v, w và trạng thái nằm trong
                            /api/pose và trong gói gửi cho robot
POST /api/check             đo kiểm bằng thước: left, right, side (mm) hoặc angle (độ), note; trả về khi đo đủ khung.
                            other = true: đặt vật khác vào, đạt khi không khung nào nhận ra
GET  /api/checks            các lần đo kiểm; /api/checks.csv là bảng mở được bằng Excel
GET  /api/backup.zip        cả thư mục dữ liệu, kèm hình của các lần đo kiểm
POST /api/camera/hello      chương trình chuyển hình giới thiệu camera, rồi gửi từng khung:
POST /api/camera/frame      uint16 little-endian, mét = giá trị × scale
POST /api/lidar/sweep       một vòng quét: kind (3d-16, 3d-32, livox, 2d), name, age (giây), columns; thân là float32
                            little-endian, mỗi điểm 3 số x, y, z (mét) hoặc 4 số, số cuối là giờ đo điểm đó (giây)
"""
from __future__ import annotations

import ipaddress
import json
import os
import re
import shutil
import socket
import tempfile
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qsl, unquote, urlsplit

import numpy as np

from . import check, dock, objects
from .engine import SETTINGS
from .objects import DeclarationError, Field

STATIC = Path(__file__).with_name("static")
TYPES = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
         ".js": "text/javascript; charset=utf-8", ".svg": "image/svg+xml"}
MAX_JSON, MAX_BINARY = 1 << 20, 64 << 20
MAX_PIXELS = 4_000_000
FRAMES = Field("frames", "Số khung hình", check.FRAMES, 1, 1000, "khung")
CSP = "default-src 'self'; img-src 'self' blob: data:; style-src 'self' 'unsafe-inline'; frame-ancestors 'self'"


class HttpError(Exception):
    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status = status


def trusted_host(host: str) -> bool:
    """Chỉ nhận địa chỉ IP và tên máy trong mạng nội bộ.

    Trang web lạ có thể trỏ tên miền CỦA NÓ về máy này để trình duyệt đọc hộ dữ liệu (DNS rebinding); lúc đó
    Host là tên miền kia.
    """
    try:
        name = urlsplit("//" + host).hostname or ""
        ipaddress.ip_address(name)
        return True
    except ValueError:
        return bool(name) and ("." not in name or name.endswith((".local", ".lan", ".internal", ".localhost")))


def view(model) -> dict:
    """Vật đã dựng, dạng JSON để trang vẽ (mm)."""
    boxes = [[*(1000 * v for v in (*b.center, *b.size)), b.yaw] for b in model.boxes]
    return {"size_mm": [round(1000 * v) for v in model.size], "boxes": [[round(v, 4) for v in b] for b in boxes],
            "dots": np.round(1000 * model.dots, 1).tolist(), "outline": np.round(1000 * model.outline, 1).tolist()}


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    timeout = 60                                 # giây; kết nối bỏ không thì đóng
    disable_nagle_algorithm = True               # không chờ gom gói: mỗi khung hình khỏi trễ thêm 40-200 ms

    # ------------------------------------------------------------------ khung chung
    def do_GET(self):
        self._serve("GET")

    def do_POST(self):
        self._serve("POST")

    def do_DELETE(self):
        self._serve("DELETE")

    def log_message(self, *args):                # mỗi giây vài chục yêu cầu: không in ra
        pass

    def _serve(self, method: str) -> None:
        try:
            self._check_source(method)
            url = urlsplit(self.path)
            query = dict(parse_qsl(url.query, keep_blank_values=True))
            body = self._body() if method == "POST" else b""
            for verb, pattern, action in ROUTES:
                m = re.fullmatch(pattern, unquote(url.path)) if verb == method else None
                if m:
                    out = action(self, *m.groups(), query=query, body=body)
                    if out is not None:
                        self._reply(200, *(out if isinstance(out, tuple) else (json.dumps(out).encode(), "application/json")))
                    return
            raise HttpError(404, "Không có trang này")
        except HttpError as ex:
            self._error(ex.status, str(ex))
        except DeclarationError as ex:
            self._error(400, str(ex))
        except (ConnectionError, TimeoutError):  # trình duyệt đóng giữa chừng
            self.close_connection = True
        except Exception as ex:  # noqa: BLE001 - một yêu cầu lỗi không được làm hỏng máy chủ
            self._error(500, f"Lỗi trong ứng dụng: {type(ex).__name__}: {ex}")

    def _check_source(self, method: str) -> None:
        host, origin = self.headers.get("Host", ""), self.headers.get("Origin")
        if not trusted_host(host) or (origin and urlsplit(origin).netloc != host):
            raise HttpError(403, "Yêu cầu đến từ trang khác")
        # Hai kiểu này trình duyệt phải hỏi trước khi gửi chéo trang, nên trang lạ không gửi lén được.
        kind = self.headers.get("Content-Type", "").split(";")[0].strip()
        if method == "POST" and kind not in ("application/json", "application/octet-stream"):
            raise HttpError(415, "Cần Content-Type application/json hoặc application/octet-stream")

    def _body(self) -> bytes:
        binary = self.headers["Content-Type"].startswith("application/octet-stream")
        try:
            n = int(self.headers.get("Content-Length", ""))
        except ValueError:
            raise HttpError(411, "Thiếu Content-Length") from None
        if not 0 <= n <= (MAX_BINARY if binary else MAX_JSON):
            raise HttpError(413, "Dữ liệu gửi lên quá lớn")
        return self.rfile.read(n)

    def _reply(self, status: int, data, kind: str, headers: dict | None = None) -> None:
        """``data``: bytes, hoặc file đang mở (quá lớn để đọc hết vào bộ nhớ)."""
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data) if isinstance(data, bytes) else data.seek(0, os.SEEK_END)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", CSP)
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if isinstance(data, bytes):
            self.wfile.write(data)
        else:
            data.seek(0)
            shutil.copyfileobj(data, self.wfile)
            data.close()

    def _error(self, status: int, message: str) -> None:
        self.close_connection = True             # thân yêu cầu có thể chưa đọc hết
        try:
            self._reply(status, json.dumps({"error": message}, ensure_ascii=False).encode(), "application/json",
                        {"Connection": "close"})
            # Đóng ngay lúc bên kia còn đang gửi thì hệ điều hành hủy luôn câu trả lời: đọc bỏ phần còn lại đã.
            self.connection.shutdown(socket.SHUT_WR)
            self.connection.settimeout(1.0)
            end = time.monotonic() + 5.0
            while self.connection.recv(1 << 16) and time.monotonic() < end:
                pass
        except OSError:
            pass

    @property
    def engine(self):
        return self.server.engine

    # ------------------------------------------------------------------ các đường dẫn
    def _page(self, name="index.html", **_):
        path = STATIC / name
        if path.suffix not in TYPES or not path.is_file():
            raise HttpError(404, "Không có file này")
        return path.read_bytes(), TYPES[path.suffix]

    def _stream(self, **_):
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        seq = -1
        while True:
            state = self.engine.wait(after=seq, timeout=5.0)
            if state is None:                    # giữ kết nối, đồng thời phát hiện trình duyệt đã đóng
                self.wfile.write(b": \n\n")
            else:
                seq = state["seq"]
                self.wfile.write(b"data: " + json.dumps(state).encode() + b"\n\n")
            self.wfile.flush()

    def _picture(self, **_):
        data = self.engine.picture()
        if not data:
            raise HttpError(404, "Chưa có hình")
        return data, "image/png"

    def _recording(self, **_):
        data, name = self.engine.recording(), "ghi-lidar.npz" if self.engine.lidar else "ghi-camera.npz"
        return data, "application/octet-stream", {"Content-Disposition": f'attachment; filename="{name}"'}

    def _backup(self, **_):
        file = tempfile.TemporaryFile()
        self.engine.backup(file)
        return file, "application/zip", {"Content-Disposition": 'attachment; filename="do-goc-lech.zip"'}

    def _objects(self, **_):
        specs = self.engine.store.all()
        for s in specs:                          # vật từ file thì phải mở file mới biết cỡ: để lúc mở xem
            boxes = objects.KINDS[s["kind"]].boxes
            s["size_mm"] = [round(1000 * v) for v in objects.build(s).size] if boxes else None
            s["title"] = objects.KINDS[s["kind"]].title
        return {"objects": specs, "selected": self.engine.selected}

    def _save(self, body, **_):
        return self.engine.save_object(_json(body))

    def _upload(self, body, query, **_):
        """Bản vẽ CAD kèm khai báo trong đường dẫn; có ``id`` là thay bản vẽ của vật cũ."""
        return self.engine.save_object(_mesh_spec(query), (query.get("suffix", "").lower(), body))

    def _preview_file(self, body, query, **_):
        spec = objects.check(_mesh_spec(query))
        return self._shown(spec, objects.build_mesh(spec["params"], query.get("suffix", "").lower(), body))

    def _delete(self, key, **_):
        self.engine.delete_object(key)
        return {}

    def _shown(self, spec, model) -> dict:
        """Vật, và xe dừng ở đâu khi vào vật đó."""
        car = self.engine.settings["robot"]
        return {**view(model), "plan": self.engine.plan_for(spec, model).view(), "robot": dock.shape(car),
                "robot_ready": car["ready"]}

    def _preview(self, body, **_):
        spec = objects.check(_json(body))
        return self._shown(spec, objects.build(spec, self.engine.store.file(spec["id"])))

    def _view(self, key, **_):
        spec = self.engine.store.get(key)
        if spec is None:
            raise HttpError(404, "Không có vật này")
        return self._shown(spec, objects.build(spec, self.engine.store.file(key)))

    def _dock(self, body, **_):
        d = _json(body)
        if d.get("stop"):
            self.engine.halt()
            return {}
        return self.engine.dock(d.get("code"))

    def _select(self, body, **_):
        self.engine.select(str(_json(body).get("id", "")))
        return {}

    def _zero(self, body, **_):
        if _json(body).get("clear"):
            self.engine.clear_zero()
        else:
            self.engine.zero()
        return {}

    def _check(self, body, **_):
        d = _json(body)
        return self.engine.check(d, int(FRAMES.read(d.get("frames", FRAMES.default))))

    def _checks_csv(self, **_):
        return check.table(self.engine.checks()["rows"]), "text/csv; charset=utf-8", {
            "Content-Disposition": 'attachment; filename="do-kiem.csv"'}

    def _remove_check(self, key="", **_):
        self.engine.remove_check(key)
        return {}

    def _scan(self, body, **_):
        return self.engine.scan(str(_json(body).get("name", "")))

    def _settings(self, **_):
        from dataclasses import asdict

        return {"values": {k: self.engine.settings[k] for k in SETTINGS},
                "fields": {k: [asdict(f) for f in v] for k, v in SETTINGS.items()},
                "robots": [{"name": name, "values": values} for name, values in dock.ROBOTS]}

    def _change(self, body, **_):
        d = _json(body)
        values = d.get("values")
        if not isinstance(values, dict):
            raise HttpError(400, "Thiếu giá trị cài đặt")
        return {"values": self.engine.update(str(d.get("section")), values)}

    def _hello(self, body, query, **_):
        w, h = _image_size(query)
        if len(body) != 8 * w * h:
            raise HttpError(400, "Bảng tia không khớp kích thước ảnh")
        self.engine.remote.describe(query.get("key", ""), np.frombuffer(body, "<f4").reshape(h, w, 2),
                                    query.get("name", "camera")[:80])
        return {}

    def _frame(self, body, query, **_):
        w, h = _image_size(query)
        try:
            scale, age = float(query["scale"]), float(query["age"])
        except (KeyError, ValueError):
            raise HttpError(400, "Thiếu scale hoặc age") from None
        if len(body) != 2 * w * h or not 0 < scale < 1:
            raise HttpError(400, "Khung hình không khớp kích thước")
        depth = np.frombuffer(body, "<u2").reshape(h, w).astype(np.float32) * np.float32(scale)
        if not self.engine.remote.push(query.get("key", ""), depth, age):
            raise HttpError(409, "Chưa biết camera này, gửi lại /api/camera/hello")
        return {}

    def _sweep(self, body, query, **_):
        n = query.get("columns", "3")
        if n not in ("3", "4"):
            raise HttpError(400, "Số cột (columns) phải là 3: x, y, z hoặc 4: x, y, z, giờ đo")
        if not body or len(body) % (4 * int(n)):
            raise HttpError(400, "Số byte không chia hết cho số điểm: mỗi số là float32")
        rows = np.frombuffer(body, "<f4").reshape(-1, int(n))
        try:
            age = float(query.get("age", 0))
        except ValueError:
            raise HttpError(400, "age phải là số giây") from None
        try:
            self.engine.remote.push_sweep(query.get("kind", ""), rows[:, :3], rows[:, 3] if n == "4" else None, age,
                                          query.get("name", "lidar")[:80])
        except ValueError as ex:
            raise HttpError(400, str(ex)) from None
        return {}


def _json(body: bytes) -> dict:
    try:
        d = json.loads(body)
    except ValueError:
        raise HttpError(400, "Dữ liệu gửi lên không phải JSON") from None
    if not isinstance(d, dict):
        raise HttpError(400, "Dữ liệu gửi lên phải là một đối tượng JSON")
    return d


def _mesh_spec(query) -> dict:
    try:
        way = json.loads(query.get("dock") or "{}")
    except ValueError:
        raise HttpError(400, "Cách xe vào phải là JSON") from None
    return {"id": query.get("id", ""), "name": query.get("name", ""), "code": query.get("code", ""), "dock": way,
            "kind": "mesh", "params": {k: v for k, v in query.items() if k in ("unit", "up", "front", "lift")}}


def _image_size(query):
    try:
        w, h = int(query["width"]), int(query["height"])
    except (KeyError, ValueError):
        raise HttpError(400, "Thiếu kích thước ảnh") from None
    if not (0 < w and 0 < h and w * h <= MAX_PIXELS):
        raise HttpError(400, "Kích thước ảnh không hợp lệ")
    return w, h


KEY = r"([\w-]+)"
ROUTES = [
    ("GET", "/", Handler._page), ("GET", r"/static/([\w-]+\.\w+)", Handler._page),
    ("GET", "/api/stream", Handler._stream), ("GET", "/api/state", lambda h, **_: h.engine.state()),
    ("GET", "/api/pose", lambda h, **_: h.engine.pose()), ("GET", r"/api/picture\.png", Handler._picture),
    ("GET", r"/api/recording\.npz", Handler._recording), ("GET", "/api/kinds", lambda h, **_: objects.describe()),
    ("GET", "/api/objects", Handler._objects), ("POST", "/api/objects", Handler._save),
    ("POST", "/api/objects/file", Handler._upload), ("GET", f"/api/objects/{KEY}/view", Handler._view),
    ("DELETE", f"/api/objects/{KEY}", Handler._delete), ("POST", "/api/preview", Handler._preview),
    ("POST", "/api/preview/file", Handler._preview_file),
    ("POST", "/api/select", Handler._select), ("POST", "/api/zero", Handler._zero),
    ("POST", "/api/dock", Handler._dock), ("POST", "/api/check", Handler._check),
    ("GET", "/api/checks", lambda h, **_: h.engine.checks()),
    ("GET", r"/api/checks\.csv", Handler._checks_csv), ("DELETE", "/api/checks", Handler._remove_check),
    ("DELETE", f"/api/checks/{KEY}", Handler._remove_check), ("GET", r"/api/backup\.zip", Handler._backup),
    ("POST", "/api/scan", Handler._scan), ("GET", "/api/settings", Handler._settings),
    ("POST", "/api/settings", Handler._change), ("POST", "/api/camera/hello", Handler._hello),
    ("POST", "/api/camera/frame", Handler._frame), ("POST", "/api/lidar/sweep", Handler._sweep),
]


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = os.name != "nt"        # Windows: cờ này cho hai chương trình cùng chiếm một cổng


def make_server(engine, host: str, port: int) -> Server:
    server = Server((host, port), Handler)
    server.engine = engine
    return server
