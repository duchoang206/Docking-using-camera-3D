"""Luồng đo của ứng dụng: từ camera tới góc lệch, đặt mốc 0, đổi vật, mất camera."""
import json
import math
import socket

import numpy as np
import pytest

from camera3d_docking.app.engine import Engine
from camera3d_docking.app.objects import DeclarationError
from camera3d_docking.cameras import CameraError
from camera3d_docking.cameras.virtual import SyntheticCamera

DEMO = {"angle": 8, "lateral": 150, "distance": 1500}


def engine(tmp_path, demo=DEMO, **camera):
    """Máy đo với camera ảo, không chờ theo giờ thật."""
    e = Engine(tmp_path, pace=False)
    e.update("camera", {"kind": "synthetic", **camera})
    e.update("demo", demo)
    return e


def run(e, n=4):
    for _ in range(n):
        e.step()
    return e.state()


def test_reads_the_angle_of_the_declared_object(tmp_path):
    s = run(engine(tmp_path))
    assert s["status"] == "OK" and s["object"]["id"] == "pallet-eur"
    assert s["pose"]["angle_deg"] == pytest.approx(8.0, abs=0.4)          # dương: phải xoay xe sang trái
    assert s["pose"]["lateral_mm"] == pytest.approx(150, abs=6)           # dương: xe ở bên trái đường tâm
    assert s["pose"]["distance_mm"] == pytest.approx(1500, abs=8)
    assert s["mount"]["height_mm"] == pytest.approx(300, abs=6)           # tự tính từ mặt sàn
    assert s["mount"]["pitch_deg"] == pytest.approx(10, abs=0.4)
    assert s["camera"]["ok"] and s["camera"]["size"] == [424, 240]
    json.dumps(s)


@pytest.mark.parametrize("demo", [{"angle": -20, "lateral": -100, "distance": 1300},
                                  {"angle": 0, "lateral": 0, "distance": 1000}])
def test_signs_follow_the_robot(tmp_path, demo):
    p = run(engine(tmp_path, demo))["pose"]
    assert (p["angle_deg"], p["lateral_mm"], p["distance_mm"]) == pytest.approx(
        (demo["angle"], demo["lateral"], demo["distance"]), abs=8)
    assert p["angle_deg"] == pytest.approx(demo["angle"], abs=0.5)


def test_every_open_page_can_show_where_the_virtual_object_really_is(tmp_path):
    """Mở trên cả máy tính và điện thoại: kéo thanh trượt ở máy này thì máy kia cũng phải ghi đúng vị trí thật."""
    e = engine(tmp_path)
    assert run(e, 1)["camera"]["demo"] == DEMO
    e.update("demo", {"angle": -12})
    assert run(e, 1)["camera"]["demo"] == {**DEMO, "angle": -12}


def test_outline_lies_on_the_object_in_the_image(tmp_path):
    e = engine(tmp_path, {"angle": 0, "lateral": 0, "distance": 1500})
    s = run(e)
    uv = np.array(s["outline"]).reshape(-1, 2, 2)
    assert len(uv) >= 10 and (uv > 0).all() and (uv < 1).all()
    assert uv[..., 0].mean() == pytest.approx(0.5, abs=0.02)              # vật ở ngay giữa hình
    width = np.ptp(uv[..., 0]) * 424
    assert width == pytest.approx(0.8 / 1.5 * 223.4, rel=0.06)            # rộng 0,8 m ở cách 1,5 m
    assert e.picture().startswith(b"\x89PNG")


def test_other_object_is_measured_after_selecting_it(tmp_path):
    e = engine(tmp_path)
    run(e, 2)
    box = e.store.save({"name": "Thùng", "kind": "box", "params": {"width": 500, "depth": 400, "height": 300}})
    e.select(box["id"])
    s = run(e)
    assert s["status"] == "OK" and s["object"]["name"] == "Thùng"
    assert s["pose"]["angle_deg"] == pytest.approx(8.0, abs=0.6)
    with pytest.raises(DeclarationError):
        e.select("khong-co")


def test_editing_the_selected_object_takes_effect(tmp_path):
    e = engine(tmp_path)
    assert run(e)["status"] == "OK"
    spec = e.store.get("pallet-eur")
    spec["params"]["width"] = 1200                                        # khai sai: camera ảo vẫn dựng theo khai báo mới
    e.save_object(spec)
    s = run(e)
    assert s["status"] == "OK" and np.ptp(np.array(s["outline"])[:, [0, 2]]) * 424 > 0.95 / 1.5 * 223


def test_zero_makes_the_current_place_read_zero_everywhere(tmp_path):
    """Camera lắp lệch trên xe: đặt mốc 0 một lần, sau đó đúng ở mọi khoảng cách và góc."""
    e = engine(tmp_path, {"angle": 3, "lateral": 40, "distance": 1500})
    assert e.state()["mount"]["zeroed"] is False
    run(e, 6)
    e.zero()
    s = run(e)
    assert all(v == round(v, 2) for v in e.settings["mount"].values())    # số hiện ở ô cài đặt đọc được
    assert s["mount"]["zeroed"] is True
    assert s["pose"]["angle_deg"] == pytest.approx(0.0, abs=0.3) and s["pose"]["lateral_mm"] == pytest.approx(0, abs=5)
    # Xe xoay thêm 10° sang phải quanh tâm camera thì vật xoay 10° sang trái
    e.update("demo", {"angle": 13, "lateral": 40, "distance": 1000})
    s = run(e)
    assert s["pose"]["angle_deg"] == pytest.approx(10.0, abs=0.5)
    again = Engine(tmp_path, pace=False)                                  # tắt mở lại vẫn nhớ
    assert run(again)["pose"]["angle_deg"] == pytest.approx(10.0, abs=0.5)
    again.clear_zero()
    assert run(again)["pose"]["angle_deg"] == pytest.approx(13.0, abs=0.5)


def test_zero_needs_a_measurement(tmp_path):
    e = Engine(tmp_path, pace=False)
    with pytest.raises(DeclarationError, match="mốc"):
        e.zero()


def test_height_and_tilt_follow_a_camera_that_is_moved(tmp_path):
    e = engine(tmp_path)
    run(e)
    e.camera.cam_h, e.camera.cam_pitch = 0.62, math.radians(22)           # người dùng cầm camera nâng lên
    s = run(e, 8)
    assert s["status"] == "OK"
    assert s["mount"]["height_mm"] == pytest.approx(620, abs=10) and s["mount"]["pitch_deg"] == pytest.approx(22, abs=0.5)
    assert s["pose"]["angle_deg"] == pytest.approx(8.0, abs=0.5)


def test_without_floor_it_says_so_instead_of_guessing(tmp_path):
    e = engine(tmp_path)
    run(e, 1)
    e.camera.cam_h, e.camera.cam_pitch = 1.5, math.radians(-35)           # nhìn lên trần
    e.update("mount", {"height": 310})                                    # đổi cài đặt: tìm lại sàn
    s = run(e, 3)
    assert s["status"] != "OK" and s["pose"] is None


def test_no_camera_tells_what_to_do_then_recovers(tmp_path):
    e = Engine(tmp_path, pace=False)
    e.open_camera = lambda kind, **k: (_ for _ in ()).throw(CameraError(f"không có {kind}"))
    s = run(e, 1)
    assert s["status"] == "NO_CAMERA" and "camera" in s["message"].lower() and s["pose"] is None
    assert "không có realsense" in s["detail"]                            # lý do của từng loại camera
    e.open_camera = lambda kind, **k: SyntheticCamera(1.6, 0.0, 5.0, mount=(0.0, 0.3, 10.0))
    assert run(e)["pose"]["angle_deg"] == pytest.approx(5.0, abs=0.4)     # cắm vào là tự chạy

    class Unplugged(SyntheticCamera):
        def read(self, timeout=2.0):
            raise CameraError("rút dây")

    e.camera.__class__ = Unplugged
    s = run(e, 1)
    assert s["status"] == "NO_CAMERA" and "rút dây" in s["detail"] and s["pose"] is None
    assert run(e)["status"] == "OK"                                       # tự mở lại


def test_looks_only_for_cameras_this_computer_can_read(tmp_path):
    """Image Docker chỉ cài SDK của vài hãng: đừng báo thiếu SDK của hãng người dùng không có."""
    e = Engine(tmp_path, pace=False, local=("orbbec",))
    e.open_camera = lambda kind, **k: (_ for _ in ()).throw(CameraError(f"không có {kind}"))
    assert run(e, 1)["detail"] == "orbbec: không có orbbec"


@pytest.mark.parametrize("kind", ["auto", "realsense", "remote"])
def test_docker_on_windows_waits_for_frames_sent_in(tmp_path, kind):
    """Container không đọc được USB: chỉ chờ hình start.bat gửi vào, chọn loại camera nào cũng vậy."""
    e = Engine(tmp_path, pace=False, local=())
    e.open_camera = None                                                  # gọi tới là lỗi ngay
    e.update("camera", {"kind": kind})
    s = run(e, 1)
    assert s["status"] == "NO_CAMERA" and "start.bat" in s["message"] and "lidar_bridge" in s["message"]
    cam = SyntheticCamera(1.6, 0.0, 5.0, mount=(0.0, 0.3, 10.0))
    for _ in range(3):
        f = cam.read()
        if not e.remote.push("k", f.depth, 0.0):
            e.remote.describe("k", f.rays, "D435")
            e.remote.push("k", f.depth, 0.0)
        s = run(e, 1)
    assert s["pose"]["angle_deg"] == pytest.approx(5.0, abs=0.4) and s["camera"]["name"] == "D435"


def test_settings_are_checked_and_remembered(tmp_path):
    e = Engine(tmp_path, pace=False)
    e.update("output", {"stop": 420, "udp": "127.0.0.1:5005"})
    assert Engine(tmp_path, pace=False).settings["output"]["stop"] == 420
    for section, values, word in (("mount", {"height": "cao"}, "Độ cao"), ("output", {"udp": "abc"}, "UDP"),
                                  ("camera", {"kind": "tivi"}, "camera"), ("linh tinh", {}, "cài đặt")):
        with pytest.raises(DeclarationError, match=word):
            e.update(section, values)
    assert e.settings["output"]["udp"] == "127.0.0.1:5005"                # giá trị sai không ghi đè
    (tmp_path / "settings.json").write_text("{hong", encoding="utf-8")
    assert Engine(tmp_path, pace=False).settings["output"]["stop"] == 350  # file hỏng: về mặc định


def test_robot_gets_every_result_and_a_stop_when_measuring_fails(tmp_path):
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(0.3)

    def received():
        out = []
        while True:
            try:
                out.append(json.loads(rx.recv(8192)))
            except TimeoutError:
                return out

    e = engine(tmp_path)
    e.update("output", {"udp": f"127.0.0.1:{rx.getsockname()[1]}", "stop": 400})
    run(e, 3)
    first, *_, m = received()
    assert first["ok"] is False                                           # đang dựng mẫu: chưa được chạy
    assert m["ok"] and m["angle_deg"] == pytest.approx(8.0, abs=0.5)
    assert m["remaining"] == pytest.approx(1.5 - 0.4, abs=0.01)           # quãng còn lại tới điểm dừng
    assert m["heading"] == pytest.approx(math.radians(-8.0), abs=0.01)
    e.close()
    assert received()[-1]["ok"] is False                                  # tắt máy đo: robot phải dừng
    rx.close()


def test_robot_packet_has_no_speed_command(tmp_path):
    """Ứng dụng chỉ đo, không lái xe: có v, w = 0 trong gói thì người dùng tưởng đó là lệnh tốc độ."""
    e = Engine(tmp_path, pace=False)
    e.update("camera", {"kind": "synthetic"})
    run(e)
    assert {"ok", "angle_deg", "lateral_mm", "distance_mm", "remaining", "lateral", "heading"} <= set(e.pose())
    assert not {"v", "w"} & set(e.pose())


def test_pose_for_robots_expires(tmp_path):
    e = engine(tmp_path)
    run(e)
    assert e.pose()["ok"] is True and e.pose()["age"] < 1.0
    e.clock = lambda real=e.clock: real() + 2.0                           # máy đo đứng im 2 giây
    late = e.pose()
    assert late["ok"] is False and "angle_deg" not in late


def test_waiting_for_a_new_result(tmp_path):
    e = engine(tmp_path)
    s = run(e, 1)
    assert e.wait(after=s["seq"], timeout=0.05) is None
    assert e.wait(after=s["seq"] - 1, timeout=0.05)["seq"] == s["seq"]


def test_recording_can_be_replayed_by_the_command_line_tool(tmp_path):
    from camera3d_docking.cameras import open_camera

    e = engine(tmp_path / "a")
    run(e, 3)
    (tmp_path / "ghi.npz").write_bytes(e.recording())
    with open_camera("replay", file=str(tmp_path / "ghi.npz")) as cam:
        assert len(list(cam)) == 3


def test_virtual_camera_also_shows_scanned_and_cad_objects(tmp_path):
    """Vật quét hoặc bản vẽ CAD không có khối hộp nào: camera ảo dựng từ chính bề mặt đã lưu."""
    from test_app_objects import box_mesh, write_stl

    e = engine(tmp_path, {"angle": 0, "lateral": 0, "distance": 1400})
    e.select(e.store.save({"name": "Thùng", "kind": "box", "params": {"width": 600, "depth": 400, "height": 400}})["id"])
    run(e)
    scanned = e.scan("Thùng đã quét")["id"]
    write_stl(tmp_path / "tu.stl", *box_mesh(500, 700, 300))              # bản vẽ: x rộng, y cao, z sâu
    cad = e.store.save({"name": "Tủ CAD", "kind": "mesh", "params": {"unit": "mm", "up": "+y", "front": "+z"}},
                       (".stl", (tmp_path / "tu.stl").read_bytes()))["id"]
    e.update("demo", DEMO)
    for key in (scanned, cad):
        e.select("pallet-eur")
        run(e, 2)
        e.select(key)
        s = run(e)
        assert s["status"] == "OK", (key, s["message"])
        assert s["pose"]["angle_deg"] == pytest.approx(8.0, abs=1.0)
        assert s["pose"]["lateral_mm"] == pytest.approx(150, abs=10)
        assert s["pose"]["distance_mm"] == pytest.approx(1500, abs=10)


def test_changing_the_object_keeps_the_live_picture(tmp_path, monkeypatch):
    """Dựng vật mới mất một hai giây: trong lúc đó vẫn thấy hình, không báo mất camera."""
    from camera3d_docking.app import objects

    e, seen, build = engine(tmp_path), [], objects.build
    box = e.store.save({"name": "Thùng", "kind": "box", "params": {}})
    run(e, 3)
    monkeypatch.setattr(objects, "build", lambda *a: seen.append((e.state(), e.picture())) or build(*a))
    e.select(box["id"])
    run(e, 1)
    state, png = seen[-1]
    assert state["status"] == "PREPARING" and state["pose"] is None
    assert state["camera"]["ok"] and state["camera"]["size"] == [424, 240] and png.startswith(b"\x89PNG")


def test_frame_rate_ignores_a_pause(tmp_path):
    e = Engine(tmp_path, pace=False)
    e.open_camera = lambda kind, **k: SyntheticCamera(1.6, 0.0, 5.0, mount=(0.0, 0.3, 10.0), fps=10.0)
    run(e, 5)
    e.camera.k += 30                                                      # ba giây không có hình (đang dựng vật mới)
    assert run(e, 4)["camera"]["fps"] == pytest.approx(10.0, abs=0.2)
