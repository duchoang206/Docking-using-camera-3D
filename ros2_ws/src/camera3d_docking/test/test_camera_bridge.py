"""tools/camera_bridge.py — chuyển hình từ camera cắm ở Windows vào ứng dụng trong Docker."""
import socket
import threading
import time

import numpy as np
import pytest

from camera3d_docking.app.engine import Engine
from camera3d_docking.app.server import make_server
from camera3d_docking.cameras import CameraError, open_first
from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core.depth import DepthFrame
from camera3d_docking.tools import camera_bridge as cb


class LiveCamera(SyntheticCamera):
    """Camera ảo có giờ chụp thật và đếm số khung như camera cắm USB."""

    def __init__(self, frames=0, yaw=6.0):
        super().__init__(1.5, 0.0, yaw, mount=(0.0, 0.3, 10.0), frames=frames)
        self.name = "D435i thử"

    def read(self, timeout=2.0):
        f = super().read(timeout)
        if f is not None:
            f.stamp = time.monotonic() - 0.02                             # chụp cách đây 20 ms
        return f


@pytest.fixture
def app(tmp_path):
    """Ứng dụng chờ hình từ xa; dừng rồi mở lại được trên đúng cổng cũ."""
    class App:
        port = 0

        def start(self):
            self.engine = Engine(tmp_path, pace=False)
            self.engine.update("camera", {"kind": "remote"})
            self.server = make_server(self.engine, "127.0.0.1", self.port)
            self.port = self.server.server_address[1]
            self.url = f"http://127.0.0.1:{self.port}"
            self.open, accept = [], self.server.get_request

            def remember():
                self.open.append(accept())
                return self.open[-1]

            self.server.get_request = remember
            threading.Thread(target=self.server.serve_forever, daemon=True).start()
            self.engine.start()

        def stop(self):
            self.server.shutdown()
            self.server.server_close()
            for conn, _ in self.open:                                     # tiến trình tắt thì mọi kết nối đứt theo
                try:
                    conn.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
            self.engine.close()

        def wait_ok(self, timeout=20.0):
            t0 = time.monotonic()
            while (s := self.engine.state())["status"] != "OK" and time.monotonic() - t0 < timeout:
                time.sleep(0.05)
            return s

    a = App()
    a.start()
    yield a
    a.stop()


def in_background(**k):
    stop = threading.Event()
    t = threading.Thread(target=cb.run, kwargs={**k, "stop": stop}, daemon=True)
    t.start()
    return stop, t


def test_camera_outside_docker_reaches_the_app(app):
    stop, t = in_background(url=app.url, opener=lambda kind, **o: LiveCamera(), say=lambda text: None)
    s = app.wait_ok()
    stop.set()
    t.join(10)
    assert s["status"] == "OK", s
    assert s["pose"]["angle_deg"] == pytest.approx(6.0, abs=0.4)
    assert s["camera"]["name"] == "D435i thử" and s["camera"]["size"] == [424, 240]
    assert not t.is_alive()


def test_app_restart_does_not_need_a_new_bridge(app):
    """Máy đo khởi động lại thì quên camera: chương trình chuyển hình tự giới thiệu lại."""
    said = []
    stop, t = in_background(url=app.url, opener=lambda kind, **o: LiveCamera(), say=said.append)
    assert app.wait_ok()["status"] == "OK"
    app.stop()
    time.sleep(0.5)
    app.start()
    s = app.wait_ok()
    stop.set()
    t.join(10)
    assert s["status"] == "OK" and s["pose"]["angle_deg"] == pytest.approx(6.0, abs=0.4)
    assert any("Chưa nối được" in line for line in said) and len(said) < 8     # báo một lần, không báo mỗi khung


def test_waits_until_a_camera_is_plugged_in(app):
    said, tries = [], []

    def opener(kind, **options):
        tries.append(kind)
        if len(tries) < 7:
            raise CameraError("chưa cắm")
        return LiveCamera(frames=2)

    cb.run(app.url, opener=opener, say=said.append, pause=lambda s: None, frames=2)
    assert tries[:4] == ["realsense", "orbbec", "oakd", "realsense"]          # thử lần lượt từng loại
    assert sum("Chưa thấy camera" in line for line in said) == 1


def test_open_first_reports_every_reason():
    def opener(kind, **options):
        raise CameraError(f"thiếu {kind}")

    with pytest.raises(CameraError) as ex:
        open_first(opener=opener)
    assert all(k in str(ex.value) for k in ("realsense", "orbbec", "oakd"))


def test_depth_survives_the_trip():
    """0,1 mm mỗi đơn vị; chỗ không đo được và chỗ xa hơn 6,5 m thành 0, không quấn vòng thành số gần."""
    z = np.array([[0.0, np.nan, 0.31234], [1.5, 6.55, 6.56], [9.0, np.inf, 65.0]], np.float32)
    back = np.frombuffer(cb.pack(z), "<u2").reshape(3, 3) * cb.SCALE
    assert back == pytest.approx(np.array([[0, 0, 0.31234], [1.5, 6.55, 0], [0, 0, 0]]), abs=6e-5)


def test_sending_keeps_up_with_the_camera(app):
    """Gửi một khung phải xong trong vài ms; chờ kiểu Nagle/ACK trễ sẽ thành 40-200 ms."""
    cam = LiveCamera()
    f = cam.read()
    sender = cb.Sender(app.url, cam.name)
    sender.send(f)
    t = []
    for k in range(20):
        t0 = time.perf_counter()
        sender.send(DepthFrame(f.depth, f.rays, time.monotonic(), k))
        t.append(time.perf_counter() - t0)
    assert np.median(t) < 0.03, np.round(t, 3)
