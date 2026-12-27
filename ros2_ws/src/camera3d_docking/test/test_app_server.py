"""Máy chủ web của ứng dụng: đường dẫn, dữ liệu vào ra, và các chặn an toàn."""
import http.client
import io
import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import zipfile
from pathlib import Path
from urllib.parse import urlencode

import numpy as np
import pytest

from camera3d_docking.app.engine import Engine
from camera3d_docking.app.server import STATIC, make_server
from camera3d_docking.cameras.lidar import SyntheticLidar
from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core.calibration import Mount


@pytest.fixture
def app(tmp_path):
    e = Engine(tmp_path, pace=False)
    e.update("camera", {"kind": "synthetic"})
    server = make_server(e, "127.0.0.1", 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield Client(server.server_address[1], e)
    server.shutdown()
    server.server_close()
    e.close()


class Client:
    def __init__(self, port, engine):
        self.port, self.engine = port, engine

    def raw(self, method, path, body=None, headers=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=20)
        c.request(method, path, body, headers or {})
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, r.headers, data

    def __call__(self, method, path, data=None, **headers):
        body = None if data is None else json.dumps(data)
        status, _, out = self.raw(method, path, body, {"Content-Type": "application/json", **headers})
        return status, json.loads(out)


def test_page_and_its_files_are_served(app):
    status, headers, page = app.raw("GET", "/")
    assert status == 200 and headers["Content-Type"].startswith("text/html") and "góc lệch" in page.decode().lower()
    for name, kind in (("app.css", "text/css"), ("app.js", "text/javascript")):
        status, headers, data = app.raw("GET", f"/static/{name}")
        assert status == 200 and headers["Content-Type"].startswith(kind) and data
    for bad in ("/static/../server.py", "/static/%2e%2e/server.py", "/static/", "/khong-co", "/static/..%5cserver.py"):
        assert app.raw("GET", bad)[0] == 404


def test_page_needs_nothing_from_the_internet(app):
    """Xưởng thường không có mạng: trang không được tải phông, thư viện từ ngoài."""
    files = [p.name for p in STATIC.iterdir()]
    assert {"index.html", "app.css", "app.js"} <= set(files)
    for name in files:
        text = app.raw("GET", f"/static/{name}")[2].decode()
        links = set(re.findall(r"(?:https?:)?//[\w.-]+\.[a-z]+[^\s'\"`)]*", text))
        assert links <= {"http://www.w3.org/2000/svg"}, (name, links)


def test_state_and_picture(app):
    app.engine.step()
    status, s = app("GET", "/api/state")
    assert status == 200 and s["status"] == "OK" and s["pose"]["angle_deg"] == pytest.approx(8, abs=0.5)
    status, headers, data = app.raw("GET", "/api/picture.png")
    assert headers["Content-Type"] == "image/png" and data[:4] == b"\x89PNG"


def test_live_stream_pushes_each_new_result(app):
    app.engine.step()
    c = http.client.HTTPConnection("127.0.0.1", app.port, timeout=10)
    c.request("GET", "/api/stream")
    r = c.getresponse()
    assert r.headers["Content-Type"] == "text/event-stream"

    def event():
        lines = []
        while (line := r.readline().decode().strip()) or not lines:
            lines.append(line)
        return json.loads(next(ln for ln in lines if ln.startswith("data:"))[5:])

    first = event()
    app.engine.step()
    assert event()["seq"] > first["seq"]
    c.close()


def test_declare_measure_and_delete_an_object(app):
    status, kinds = app("GET", "/api/kinds")
    assert status == 200 and kinds["box"]["fields"][0]["label"] and kinds["pallet"]["presets"]
    spec = {"name": "Tủ điện", "kind": "box", "params": {"width": 500, "depth": 300, "height": 700}}
    status, view = app("POST", "/api/preview", spec)
    assert status == 200 and view["size_mm"] == [500, 300, 700] and view["boxes"] and view["outline"]
    status, saved = app("POST", "/api/objects", spec)
    assert status == 200 and saved["id"]
    assert app("POST", "/api/select", {"id": saved["id"]})[0] == 200
    app.engine.step()
    app.engine.step()
    assert app("GET", "/api/state")[1]["object"]["name"] == "Tủ điện"
    status, all_ = app("GET", "/api/objects")
    assert [o["name"] for o in all_["objects"]][-1] == "Tủ điện" and all_["selected"] == saved["id"]
    assert all_["objects"][-1]["size_mm"] == [500, 300, 700] and all_["objects"][0]["title"] == "Pallet"
    assert app("DELETE", f"/api/objects/{saved['id']}")[0] == 200
    assert saved["id"] not in [o["id"] for o in app("GET", "/api/objects")[1]["objects"]]


def test_mistakes_come_back_as_readable_messages(app):
    status, out = app("POST", "/api/objects", {"name": "x", "kind": "box", "params": {"width": "rộng"}})
    assert status == 400 and "Rộng" in out["error"]
    assert app("POST", "/api/settings", {"section": "camera", "values": {"kind": "tivi"}})[0] == 400
    assert app.raw("POST", "/api/objects", "{hong", {"Content-Type": "application/json"})[0] == 400
    assert app("POST", "/api/objects", [1, 2])[0] == 400
    assert app("GET", "/api/khong-co")[0] == 404
    assert app("DELETE", "/api/objects/pallet-eur")[0] == 400              # vật cuối cùng


def test_cad_file_upload(app):
    V = [(x, y, z) for x in (0, 200.0) for y in (0, 500.0) for z in (0, 300.0)]
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6),
         (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    obj = "".join(f"v {x} {y} {z}\n" for x, y, z in V) + "".join(f"f {a+1} {b+1} {c+1}\n" for a, b, c in F)
    q = "/api/objects/file?name=H%E1%BB%99p&suffix=.obj&unit=mm&up=%2Bz&front=-x"
    status, _, data = app.raw("POST", q, obj.encode(), {"Content-Type": "application/octet-stream"})
    out = json.loads(data)
    assert status == 200 and out["name"] == "Hộp" and out["kind"] == "mesh"
    assert app("GET", f"/api/objects/{out['id']}/view")[1]["size_mm"] == pytest.approx([500, 200, 300], abs=8)
    status, _, data = app.raw("POST", q, b"rac", {"Content-Type": "application/octet-stream"})
    assert status == 400 and "CAD" in json.loads(data)["error"]


def test_cad_file_keeps_its_code_and_docking_way(app):
    from test_app_objects import box_mesh

    V, F = box_mesh(500, 700, 300)
    obj = ("".join(f"v {x} {y} {z}\n" for x, y, z in V) + "".join(f"f {a+1} {b+1} {c+1}\n" for a, b, c in F)).encode()
    octet = {"Content-Type": "application/octet-stream"}
    q = urlencode({"suffix": ".obj", "name": "Xe", "code": "x7", "dock": json.dumps({"way": "under", "offset": 40})})
    status, _, data = app.raw("POST", f"/api/preview/file?{q}", obj, octet)
    assert status == 200 and json.loads(data)["plan"]["way"] == "under"
    status, _, data = app.raw("POST", f"/api/objects/file?{q}", obj, octet)
    saved = json.loads(data)
    assert status == 200 and saved["code"] == "X7" and saved["dock"]["offset"] == 40
    status, _, data = app.raw("POST", "/api/preview/file?suffix=.obj&dock=%7B", obj, octet)
    assert status == 400 and json.loads(data)["error"]


def test_cad_file_can_be_seen_before_saving(app):
    """Chọn nhầm trục thì thấy ngay trên hình, chưa lưu gì."""
    from test_app_objects import box_mesh

    V, F = box_mesh(500, 700, 300)                                        # x rộng, y cao, z sâu
    obj = "".join(f"v {x} {y} {z}\n" for x, y, z in V) + "".join(f"f {a+1} {b+1} {c+1}\n" for a, b, c in F)
    before = len(app("GET", "/api/objects")[1]["objects"])
    octet = {"Content-Type": "application/octet-stream"}
    for up, front, size in (("%2By", "%2Bz", [500, 300, 700]), ("%2Bz", "%2By", [500, 700, 300])):
        status, _, data = app.raw("POST", f"/api/preview/file?suffix=.OBJ&unit=mm&up={up}&front={front}", obj.encode(), octet)
        assert status == 200 and json.loads(data)["size_mm"] == pytest.approx(size, abs=8)
    assert app.raw("POST", "/api/preview/file?suffix=.exe", b"MZ", octet)[0] == 400
    assert len(app("GET", "/api/objects")[1]["objects"]) == before


def test_zero_scan_and_settings(app):
    for _ in range(4):
        app.engine.step()
    assert app("POST", "/api/zero", {})[0] == 200
    app.engine.step()
    assert app("GET", "/api/state")[1]["pose"]["angle_deg"] == pytest.approx(0, abs=0.4)
    assert app("POST", "/api/zero", {"clear": True})[0] == 200
    status, out = app("POST", "/api/scan", {"name": "Vật quét"})
    assert status == 200 and out["kind"] == "scan" and out["name"] == "Vật quét"
    status, s = app("GET", "/api/settings")
    assert status == 200 and s["values"]["camera"]["kind"] == "synthetic" and s["fields"]["mount"][0]["label"]
    assert app("POST", "/api/settings", {"section": "demo", "values": {"angle": -12}})[1]["values"]["angle"] == -12


def test_check_with_a_ruler_and_its_table(app):
    app.engine.update("demo", {"angle": 8, "lateral": 0, "distance": 1200})
    for _ in range(2):
        app.engine.step()
    status, before = app("GET", "/api/checks")
    assert status == 200 and before == {"rows": [], "overview": before["overview"], "width_mm": 800}
    status, row = app("POST", "/api/check", {"left": "1132,6", "right": 1244, "note": "xoay trái", "frames": 5})
    assert status == 200 and row["frames"] == 5 and row["passed"] is True and row["angle"]["true"] == pytest.approx(8, abs=0.02)
    status, wrong = app("POST", "/api/check", {"left": 1100})
    assert status == 400 and "cả hai góc" in wrong["error"]
    assert app("POST", "/api/check", {"frames": 0})[0] == 400
    app("POST", "/api/check", {"frames": 2})
    status, after = app("GET", "/api/checks")
    assert [r["frames"] for r in after["rows"]] == [5, 2] and after["overview"]["runs"] == 2
    status, headers, data = app.raw("GET", "/api/checks.csv")
    assert status == 200 and headers["Content-Disposition"] == 'attachment; filename="do-kiem.csv"'
    assert headers["Content-Type"].startswith("text/csv") and "xoay trái" in data.decode("utf-8-sig")
    assert app("DELETE", f"/api/checks/{row['id']}")[0] == 200 and len(app("GET", "/api/checks")[1]["rows"]) == 1
    assert app("DELETE", "/api/checks")[0] == 200 and app("GET", "/api/checks")[1]["rows"] == []


def test_everything_measured_leaves_in_one_file(app, tmp_path):
    """Trong Docker, dữ liệu nằm ở chỗ khó lấy ra: trang phải tải được hết về một file, giải nén ra là dùng được."""
    app.engine.step()
    row = app("POST", "/api/check", {"frames": 2})[1]
    status, headers, data = app.raw("GET", "/api/backup.zip")
    assert status == 200 and headers["Content-Type"] == "application/zip"
    assert headers["Content-Disposition"] == 'attachment; filename="do-goc-lech.zip"'
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        assert {"do-kiem.json", "settings.json", "objects/pallet-eur.json", f"do-kiem/{row['id']}.npz"} <= set(z.namelist())
        z.extractall(tmp_path / "may-khac")
    assert Engine(tmp_path / "may-khac", pace=False).checks()["rows"] == [row]


def test_robot_is_sent_into_an_object_and_stopped(app):
    for _ in range(2):
        app.engine.step()
    assert app("GET", "/api/state")[1]["plan"]["blocked"] == ""
    status, plan = app("POST", "/api/dock", {"code": "p1"})
    assert status == 200 and plan["way"] == "fork" and plan["goal_mm"] == -350
    app.engine.step()
    assert app("GET", "/api/state")[1]["dock"]["running"] and "v" in app("GET", "/api/pose")[1]
    assert app("POST", "/api/dock", {"stop": True}) == (200, {})
    app.engine.step()
    pose = app("GET", "/api/pose")[1]
    assert pose["v"] == pose["w"] == 0.0 and pose["dock"]["state"] == "IDLE" and not pose["dock"]["running"]
    for bad in ({"code": "Z9"}, {}, {"code": 5}, {"code": None}):
        status, out = app("POST", "/api/dock", bad)
        assert status == 400 and "mã" in out["error"].lower()


def test_preview_tells_where_the_robot_stops(app):
    spec = {"kind": "pallet", "params": {}, "dock": {"way": "fork", "gap": 80}}
    status, out = app("POST", "/api/preview", spec)
    assert status == 200 and out["plan"]["goal_mm"] == -380 and out["plan"]["problems"] == [] and out["size_mm"]
    assert out["robot_ready"] is False                               # chưa khai xe: đang vẽ theo xe mẫu
    body, left, right = out["robot"]
    assert body == [-500, -350, 300, 350] and left[0] == 300 and left[2] == 1450 and left[1] == -right[3] == 110
    assert app("GET", "/api/objects/pallet-eur/view")[1]["plan"]["goal_mm"] == -350
    app("POST", "/api/settings", {"section": "robot", "values": {"forks": False}})
    out = app("POST", "/api/preview", spec)[1]
    assert "càng" in out["plan"]["problems"][0] and len(out["robot"]) == 1
    for wrong in ([], "fork", {"way": "bay"}, {"gap": "xa"}):
        status, out = app("POST", "/api/preview", {**spec, "dock": wrong})
        assert status == (200 if not isinstance(wrong, dict) else 400), (wrong, out)


def test_settings_page_offers_common_robots(app):
    robots = app("GET", "/api/settings")[1]["robots"]
    assert len(robots) >= 2
    for r in robots:
        status, out = app("POST", "/api/settings", {"section": "robot", "values": r["values"]})
        assert status == 200 and out["values"]["ready"] is False, r["name"]           # số mẫu, chưa phải số của xe thật


def test_pose_for_robots(app):
    app.engine.step()                                                      # khung đầu còn phải dựng mẫu, khá chậm
    app.engine.step()
    status, p = app("GET", "/api/pose")
    assert status == 200 and p["ok"] is True and {"angle_deg", "lateral_mm", "distance_mm", "heading", "age"} <= set(p)


def test_recording_download(app):
    assert app.raw("GET", "/api/recording.npz")[0] == 400                  # chưa có khung nào
    app.engine.step()
    status, headers, data = app.raw("GET", "/api/recording.npz")
    assert status == 200 and data[:2] == b"PK" and headers["Content-Disposition"] == 'attachment; filename="ghi-camera.npz"'
    app("POST", "/api/settings", {"section": "camera", "values": {"kind": "lidar-2d"}})
    app.engine.step()                                                      # mở lại thì cần --lidar: tên file nói rõ
    assert "ghi-lidar.npz" in app.raw("GET", "/api/recording.npz")[1]["Content-Disposition"]


def test_frames_from_another_program(app):
    """Camera nằm ở Windows, máy đo nằm trong Docker: khung hình tới qua HTTP."""
    app.engine.step()                                                      # dựng vật trước: hình từ xa chỉ được coi là mới trong 2 giây
    app.engine.update("camera", {"kind": "auto"})
    app.engine.open_camera = None                                          # không được mở camera cắm tại chỗ
    cam = SyntheticCamera(1.5, 0.0, -10.0, mount=(0.0, 0.3, 10.0))
    f = cam.read()
    h, w = f.depth.shape
    mm = (f.depth * 10000 + 0.5).astype("<u2").tobytes()
    octet = {"Content-Type": "application/octet-stream"}
    q = f"key=abc&width={w}&height={h}"
    assert app.raw("POST", f"/api/camera/frame?{q}&scale=0.0001&age=0.02", mm, octet)[0] == 409   # chưa giới thiệu
    assert app.raw("POST", f"/api/camera/hello?{q}&name=D435i", f.rays.astype("<f4").tobytes(), octet)[0] == 200
    for _ in range(3):
        assert app.raw("POST", f"/api/camera/frame?{q}&scale=0.0001&age=0.02", mm, octet)[0] == 200
        app.engine.step()
    s = app("GET", "/api/state")[1]
    assert s["camera"]["name"] == "D435i" and s["pose"]["angle_deg"] == pytest.approx(-10, abs=0.5)
    for bad in (mm[:-2], b""):
        assert app.raw("POST", f"/api/camera/frame?{q}&scale=0.0001&age=0.02", bad, octet)[0] == 400
    assert app.raw("POST", "/api/camera/hello?key=x&width=99999&height=99999&name=x", b"1", octet)[0] == 400


def test_lidar_sweeps_from_another_program(app):
    """Mỗi vòng quét một yêu cầu, tự ghi đủ loại và tên lidar nên chương trình gửi viết bằng ngôn ngữ nào cũng ngắn."""
    app.engine.step()
    app.engine.update("camera", {"kind": "remote"})
    app.engine.open_camera = None
    lidar = SyntheticLidar("3d-32", 1.5, 0.0, -10.0, mount=Mount(0.0, 0.0, 0.3, 0.0, 0.0, 0.0))
    octet, q = {"Content-Type": "application/octet-stream"}, "/api/lidar/sweep?kind=3d-32&name=VLP-32C&age=0.02"
    for _ in range(4):
        f = lidar.read()
        rows = np.c_[f.points, f.times].astype("<f4")
        assert app.raw("POST", q + "&columns=4", rows.tobytes(), octet)[0] == 200
        app.engine.step()
    s = app("GET", "/api/state")[1]
    assert s["camera"]["name"] == "VLP-32C" and s["camera"]["points"] == len(rows)
    assert s["pose"]["angle_deg"] == pytest.approx(-10, abs=0.5)
    assert app.raw("POST", q, rows[:, :3].tobytes(), octet)[0] == 200       # không biết giờ từng điểm: chỉ gửi x, y, z
    xyz = rows[:, :3].tobytes()
    for bad, body, word in ((q, xyz[:-2], "điểm"), (q + "&columns=5", xyz, "cột"), (q.replace("3d-32", "vlp"), xyz, "3d-16"),
                            (q.replace("0.02", "abc"), xyz, "age")):
        status, _, out = app.raw("POST", bad, body, octet)
        assert status == 400 and word in json.loads(out)["error"], bad


def test_other_web_sites_cannot_use_the_app(app):
    """Trang web lạ mở cùng trình duyệt không được đọc camera hay đổi cài đặt."""
    good = {"Content-Type": "application/json"}
    body = json.dumps({"section": "output", "values": {"udp": "6.6.6.6:1"}})
    assert app.raw("POST", "/api/settings", body, {**good, "Origin": "http://trang-la.com"})[0] == 403
    assert app.raw("POST", "/api/settings", body, {"Content-Type": "text/plain"})[0] == 415       # form thường
    assert app.raw("GET", "/api/state", None, {"Host": "trang-la.com"})[0] == 403                 # DNS rebinding
    for host in ("localhost:8080", "192.168.1.20:8080", "may-do:8080", "may-do.local", "[::1]:8080"):
        assert app.raw("GET", "/api/state", None, {"Host": host})[0] == 200
    ok = {**good, "Origin": f"http://127.0.0.1:{app.port}", "Host": f"127.0.0.1:{app.port}"}
    assert app.raw("POST", "/api/settings", json.dumps({"section": "output", "values": {}}), ok)[0] == 200
    assert app.engine.settings["output"]["udp"] == ""


def test_too_large_uploads_are_refused(app):
    c = http.client.HTTPConnection("127.0.0.1", app.port, timeout=10)
    c.putrequest("POST", "/api/objects")
    c.putheader("Content-Type", "application/json")
    c.putheader("Content-Length", str(10**10))
    c.endheaders()
    assert c.getresponse().status == 413
    c.close()


def test_a_refusal_arrives_even_when_the_data_is_still_on_its_way(app):
    """Từ chối rồi đóng ngay lúc bên kia còn đang gửi thì Windows hủy luôn câu trả lời: người dùng chỉ thấy mất kết nối."""
    for path, size, status in (("/api/settings", 200_000, b"415"), ("/api/objects", 2_000_000, b"415")):
        with socket.create_connection(("127.0.0.1", app.port), timeout=10) as c:
            c.sendall(f"POST {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: text/plain\r\n"
                      f"Content-Length: {size}\r\n\r\n".encode())
            time.sleep(0.1)                                               # máy chủ có thể đã trả lời xong
            for _ in range(0, size, 50_000):
                c.sendall(b"x" * 50_000)
            assert c.recv(100).split()[1] == status


def test_the_measuring_loop_survives_a_browser_that_leaves(app):
    app.engine.step()
    s = socket.create_connection(("127.0.0.1", app.port), timeout=5)
    s.sendall(b"GET /api/stream HTTP/1.1\r\nHost: localhost\r\n\r\n")
    assert b"200" in s.recv(100)
    s.close()
    for _ in range(3):
        app.engine.step()
    assert app("GET", "/api/state")[0] == 200
    assert np.isfinite(app.engine.state()["pose"]["angle_deg"])


@pytest.mark.skipif(os.name == "nt", reason="Windows không có tín hiệu SIGTERM")
def test_container_stops_at_once(tmp_path):
    """docker stop gửi SIGTERM; không xử lý thì mỗi lần dừng phải chờ 10 giây rồi bị giết ngang."""
    p = subprocess.Popen([sys.executable, "-m", "camera3d_docking.app", "--port", "0", "--data", str(tmp_path)],
                         stdout=subprocess.PIPE, text=True, cwd=Path(__file__).parents[1],
                         env={**os.environ, "PYTHONNOUSERSITE": "1", "PYTHONUNBUFFERED": "1"})
    assert "http://localhost:" in p.stdout.readline()
    time.sleep(0.5)
    p.send_signal(signal.SIGTERM)
    assert p.wait(5) == 0
