"""Ứng dụng đo góc bằng lidar: lidar ảo, vòng quét gửi tới qua mạng, đổi qua lại với camera."""
import json
import math

import numpy as np
import pytest

from camera3d_docking.app.engine import Engine
from camera3d_docking.app.objects import DeclarationError
from camera3d_docking.cameras.lidar import MOUNTS, LidarFile, SyntheticLidar
from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.lidar import MODELS

KINDS = ["3d-16", "3d-32", "livox", "2d"]


def run(e, n=4):
    for _ in range(n):
        e.step()
    return e.state()


def virtual(tmp_path, kind, angle=8, lateral=150, distance=1500):
    e = Engine(tmp_path, pace=False)
    e.update("camera", {"kind": "lidar-" + kind})
    e.update("demo", {"angle": angle, "lateral": lateral, "distance": distance})
    return e


def waiting(tmp_path):
    """Máy đo đang chờ dữ liệu gửi tới."""
    e = Engine(tmp_path, pace=False, local=())
    e.open_camera = None
    e.step()
    return e


def send(e, lidar, kind, n=1, name="VLP-16"):
    for _ in range(n):
        f = lidar.read()
        e.remote.push_sweep(kind, f.points, f.times, 0.01, name)
        e.step()
    return e.state()


@pytest.mark.parametrize("kind", KINDS)
def test_virtual_lidar_measures_the_declared_object(tmp_path, kind):
    e = virtual(tmp_path, kind)
    s = run(e, 12)
    assert s["status"] == "OK" and s["object"]["id"] == "pallet-eur", s["detail"]
    assert s["pose"]["angle_deg"] == pytest.approx(8.0, abs=0.5)
    assert s["pose"]["lateral_mm"] == pytest.approx(150, abs=10)
    assert s["pose"]["distance_mm"] == pytest.approx(1500, abs=12)
    cam = s["camera"]
    assert cam["ok"] and cam["demo"] and cam["lidar"] == kind and cam["points"] > 300
    uv = np.array(s["outline"]).reshape(-1, 2)
    assert len(uv) >= 20 and (uv > 0).all() and (uv < 1).all()              # cả vật nằm gọn trong hình
    assert e.picture().startswith(b"\x89PNG") and len(s["top"]["points"]) > 40
    json.dumps(s)


def test_mounting_height_comes_from_the_floor(tmp_path):
    s = run(virtual(tmp_path, "3d-32"), 3)
    assert s["mount"]["height_mm"] == pytest.approx(1000 * MOUNTS["3d-32"].z, abs=8)
    assert abs(s["mount"]["pitch_deg"]) < 0.4


def test_turning_off_automatic_mounting_keeps_the_values_in_use(tmp_path):
    """Bỏ chọn tự tính thì các ô phải mang số đang dùng, không phải số mặc định: chúc 10° là sai hẳn với lidar."""
    e = virtual(tmp_path, "3d-32")
    run(e, 3)
    m = e.update("mount", {"auto": False})
    assert m["height"] == pytest.approx(300, abs=8) and abs(m["pitch"]) < 0.4 and abs(m["roll"]) < 0.4
    assert all(v == round(v, 2) for v in m.values())
    assert run(e, 3)["pose"]["angle_deg"] == pytest.approx(8.0, abs=0.5)
    assert e.update("mount", {"auto": True, "height": 500})["height"] == 500
    run(e, 2)
    assert e.update("mount", {"auto": False, "height": 420})["height"] == 420       # số người dùng gõ thì giữ nguyên


def test_other_objects_with_a_lidar(tmp_path):
    e = virtual(tmp_path, "3d-32", angle=-12, lateral=-80, distance=1400)
    run(e, 2)
    box = e.store.save({"name": "Thùng", "kind": "box", "params": {"width": 600, "depth": 400, "height": 400}})
    e.select(box["id"])
    s = run(e, 6)
    assert s["status"] == "OK" and s["pose"]["angle_deg"] == pytest.approx(-12.0, abs=0.6), s["detail"]


def test_virtual_lidar_also_shows_cad_objects(tmp_path):
    from test_app_objects import box_mesh, write_stl

    e = virtual(tmp_path, "3d-32", angle=6, lateral=0, distance=1400)
    write_stl(tmp_path / "tu.stl", *box_mesh(500, 700, 300))              # bản vẽ: x rộng, y cao, z sâu
    cad = e.store.save({"name": "Tủ CAD", "kind": "mesh", "params": {"unit": "mm", "up": "+y", "front": "+z"}},
                       (".stl", (tmp_path / "tu.stl").read_bytes()))
    e.select(cad["id"])
    s = run(e, 8)
    assert s["status"] == "OK" and s["pose"]["angle_deg"] == pytest.approx(6.0, abs=1.0), s["detail"]
    assert s["pose"]["distance_mm"] == pytest.approx(1400, abs=15)


def test_sweeps_sent_in_are_measured(tmp_path):
    e = waiting(tmp_path)
    s = send(e, SyntheticLidar("3d-32", 1.6, 0.0, -7.0, mount=Mount(0.0, 0.0, 0.35, 0.0, 3.0, 0.0)), "3d-32", 4)
    assert s["status"] == "OK" and s["pose"]["angle_deg"] == pytest.approx(-7.0, abs=0.5)
    assert s["camera"]["name"] == "VLP-16" and s["camera"]["lidar"] == "3d-32" and not s["camera"]["demo"]
    assert s["mount"]["height_mm"] == pytest.approx(350, abs=10) and s["mount"]["pitch_deg"] == pytest.approx(3, abs=0.4)


def test_lidar_may_be_bolted_on_in_any_direction(tmp_path):
    """Lidar quay cả vòng: dây ra hướng nào cũng được, chỉ cần khai đã xoay bao nhiêu."""
    e = waiting(tmp_path)
    e.update("mount", {"yaw": 120})
    s = send(e, SyntheticLidar("3d-32", 1.6, 0.0, 5.0, mount=Mount(0.0, 0.0, 0.3, 0.0, 0.0, 120.0)), "3d-32", 4)
    assert s["status"] == "OK" and s["pose"]["angle_deg"] == pytest.approx(5.0, abs=0.5), s["detail"]
    uv = np.array(s["outline"]).reshape(-1, 2)
    assert len(uv) and uv[:, 0].mean() == pytest.approx(0.5, abs=0.1)     # hình vẫn nhìn về phía trước xe


def test_zero_with_a_lidar_that_faces_backwards(tmp_path, monkeypatch):
    """Lidar gắn quay lưng: góc của vật trong trục lidar nhảy qua lại giữa 180° và -180°, lấy trung bình thường là sai."""
    e = waiting(tmp_path)
    e.update("mount", {"yaw": 180})
    send(e, SyntheticLidar("3d-32", 1.6, 0.0, 0.0, mount=Mount(0.0, 0.0, 0.3, 0.0, 0.0, 180.0)), "3d-32", 4)
    wobbling = {"poses": [(1.6, 0.0, 0.002), (1.6, 0.0, -0.002)] * 15}     # nhiễu làm số đo dao động quanh 0
    monkeypatch.setattr(e, "_collect", lambda *_: wobbling)
    e.zero()
    s = send(e, SyntheticLidar("3d-32", 1.6, 0.0, 0.0, mount=Mount(0.0, 0.0, 0.3, 0.0, 0.0, 180.0), seed=5), "3d-32", 4)
    assert s["pose"] is not None and s["pose"]["angle_deg"] == pytest.approx(0.0, abs=0.4), e.settings["mount"]
    assert abs(e.settings["mount"]["yaw"]) == pytest.approx(180, abs=1)


def test_flat_lidar_asks_for_its_height(tmp_path):
    """Lidar 2D không thấy sàn: không được đoán độ cao, vì sai độ cao là so nhầm lát cắt."""
    e, lidar = waiting(tmp_path), SyntheticLidar("2d", 1.6, 0.0, 10.0, mount=Mount(0.0, 0.0, 0.06, 0.0, 0.0, 0.0))
    s = send(e, lidar, "2d", 2)
    assert s["status"] == "NO_HEIGHT" and "độ cao" in s["message"].lower() and s["pose"] is None
    assert e.picture().startswith(b"\x89PNG")                             # vẫn thấy lidar đang chạy
    e.update("mount", {"auto": False, "height": 60, "pitch": 0})
    s = send(e, lidar, "2d", 3)
    assert s["status"] == "OK" and s["pose"]["angle_deg"] == pytest.approx(10.0, abs=0.5), s["detail"]


def test_flat_lidar_that_passes_over_the_object_says_so(tmp_path):
    e = waiting(tmp_path)
    e.update("mount", {"auto": False, "height": 400, "pitch": 0})
    s = send(e, SyntheticLidar("2d", mount=Mount(0.0, 0.0, 0.4, 0.0, 0.0, 0.0)), "2d", 2)
    assert s["status"] == "SETUP_ERROR" and "400 mm" in s["message"] and s["pose"] is None


def test_switching_between_a_camera_and_a_lidar(tmp_path):
    """Hai chương trình thay nhau gửi: mỗi lần đổi cảm biến phải dựng lại bộ đo, không dùng nhầm tham số của nhau."""
    e = waiting(tmp_path)
    cam, lidar = SyntheticCamera(1.6, 0.0, 5.0, mount=(0.0, 0.3, 10.0)), SyntheticLidar(
        "3d-32", 1.6, 0.0, -9.0, mount=Mount(0.0, 0.0, 0.3, 0.0, 0.0, 0.0))
    e.remote.describe("k", cam.rays, "D435")
    for _ in range(2):
        for _ in range(4):
            e.remote.push("k", cam.read().depth, 0.0)
            e.step()
        s = e.state()
        assert s["camera"]["lidar"] == "" and s["pose"]["angle_deg"] == pytest.approx(5.0, abs=0.4), s["detail"]
        s = send(e, lidar, "3d-32", 4)
        assert s["camera"]["lidar"] == "3d-32" and s["pose"]["angle_deg"] == pytest.approx(-9.0, abs=0.5), s["detail"]


def test_damaged_points_are_ignored(tmp_path):
    e, lidar = waiting(tmp_path), SyntheticLidar("3d-32", 1.6, 0.0, 4.0, mount=Mount(0.0, 0.0, 0.3, 0.0, 0.0, 0.0))
    for _ in range(4):
        f = lidar.read()
        P = np.vstack([f.points, np.full((50, 3), np.nan), np.zeros((50, 3)), [[np.inf, 0.0, 0.0]]])
        e.remote.push_sweep("3d-32", P, np.r_[f.times, np.zeros(101)], 0.01, "x")
        e.step()
    assert e.state()["pose"]["angle_deg"] == pytest.approx(4.0, abs=0.5)
    with pytest.raises(ValueError, match="3d-16"):
        e.remote.push_sweep("vlp99", f.points, None, 0.0, "x")


def test_lidar_recording_can_be_replayed(tmp_path):
    e = virtual(tmp_path / "a", "2d")
    run(e, 4)
    (tmp_path / "ghi.npz").write_bytes(e.recording())
    frames = list(LidarFile(tmp_path / "ghi.npz", MODELS["2d"]))
    assert len(frames) == 4 and frames[0].planar and frames[0].times is not None


def test_scanning_an_object_needs_a_camera(tmp_path):
    e = virtual(tmp_path, "3d-32")
    run(e, 2)
    with pytest.raises(DeclarationError, match="lidar"):
        e.scan("Vật lạ")


def test_words_fit_the_sensor(tmp_path):
    """Đang dùng lidar mà màn hình bảo "chúc camera xuống" thì người dùng không biết làm gì."""
    e = virtual(tmp_path, "3d-16")
    run(e, 1)
    e.camera.boxes, e.camera.extra = [], []
    e.camera.mount = Mount(0.0, 0.0, 0.3, 0.0, -30.0, 0.0)                # ngửa lên trời: không thấy sàn
    e.update("mount", {"height": 310})
    s = run(e, 2)
    assert s["status"] == "NO_FLOOR" and "lidar" in s["message"] and "camera" not in s["message"]
    assert math.isfinite(s["camera"]["fps"])
