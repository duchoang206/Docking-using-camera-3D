"""Công cụ chạy không cần ROS: giao thức, live, calibrate_camera, sim_docking."""
import json
import math
import re
import socket

import numpy as np
import pytest

from camera3d_docking.app import dock, objects
from camera3d_docking.cameras.virtual import SyntheticCamera, save_recording
from camera3d_docking.core import protocol
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.control import FsmParams, PathError
from camera3d_docking.core.fileio import read_pcd, write_pcd
from camera3d_docking.core.pipeline import DockFix
from camera3d_docking.core.shapes import Box
from camera3d_docking.core.stereo import StereoNoise
from camera3d_docking.core.template import Template, resolve_template, template_from_boxes
from camera3d_docking.tools import calibrate_camera, live, sim_docking

FIX = DockFix(age=0.05, object=(1.8, 0.1, 0.14), goal=(1.45, 0.05, 0.14),
              error=PathError(1.4461, 0.1512, -0.14), staging=(0.2, -0.1, 0.14))


def test_dock_line_for_microcontroller():
    line = protocol.encode_line(7, FIX, 0.2, -0.351)
    body, cs = line.strip()[1:].split("*")
    assert body == "DOCK,7,1,1446,151,-140,200,-351"
    assert int(cs, 16) == int(np.bitwise_xor.reduce(np.frombuffer(body.encode(), np.uint8)))
    assert protocol.encode_line(8, None).startswith("$DOCK,8,0,0,0,0,0,0*")       # ok = 0 -> robot dừng


def test_odom_from_robot_and_broken_lines():
    good = protocol._frame("ODOM,1200,-35,1571")
    assert protocol.decode_odom(good) == pytest.approx((1.2, -0.035, 1.571))
    assert protocol.decode_odom('{"x": 1.2, "y": 0, "yaw": 0.5}') == (1.2, 0.0, 0.5)
    for bad in (good.replace("1200", "1300"), good[:-4], "", "$", "rác", "$ODOM,1,2*00", '{"x": 1}', "{"):
        assert protocol.decode_odom(bad) is None


def test_live_sends_coordinates_over_udp_and_records(tmp_path, capsys):
    """Camera ảo -> UDP JSON; ghi lại; phát lại file ghi cho cùng tọa độ."""
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(5.0)
    udp = f"127.0.0.1:{rx.getsockname()[1]}"
    rec, pcd = tmp_path / "ghi.npz", tmp_path / "c.pcd"
    assert live.main(["--frames", "2", "--udp", udp, "--record", str(rec), "--save-pcd", str(pcd)]) == 0
    msgs = [json.loads(rx.recv(4096)) for _ in range(3)]
    m = msgs[1]
    assert m["ok"] and m["status"] == "OK" and m["v"] == m["w"] == 0.0            # không --dock: không lái
    assert m["object"] == pytest.approx([1.8, 0.10, math.radians(8.0)], abs=0.01)
    assert m["remaining"] == pytest.approx(1.446, abs=0.01) and "staging" in m
    assert msgs[2]["ok"] is False and msgs[2]["status"] == "STOPPED"              # thoát là báo dừng
    d = read_pcd(pcd)
    assert abs(np.median(d["z"][d["z"] < 0.02])) < 0.005                          # cloud đã ở base_link
    Mount().save(tmp_path / "mount.json")
    assert live.main(["--camera", "replay", "--file", str(rec), "--udp", udp, "--dock",
                      "--mount", str(tmp_path / "mount.json")]) == 0
    again = [json.loads(rx.recv(4096)) for _ in range(3)][1]
    rx.close()
    assert again["object"] == pytest.approx(m["object"], abs=0.002)
    assert again["v"] > 0.0                                                       # có --dock: có lệnh lái
    assert "lệch ngang" in capsys.readouterr().out


def measured(camera, template, tmp_path, capsys):
    """[(x, y, góc)] mà `live` đo được trong 3 khung ghi từ camera ảo."""
    record = tmp_path / "ghi.npz"
    save_recording(record, [camera.read() for _ in range(3)])
    assert live.main(["--camera", "replay", "--file", str(record), "--template", str(template)]) == 0
    out = capsys.readouterr().out
    return [tuple(map(float, m)) for m in re.findall(r" OK .* x=(\S+) y=(\S+) yaw= *(\S+)°", out)]


@pytest.mark.parametrize("distance", [1.5, 2.3])
def test_live_measures_a_small_box(distance, tmp_path, capsys):
    """Thùng 20 cm: ở 1.5 m từng bị từ chối vì dùng tham số của pallet, ở 2.3 m vì chỉ lấy một phần tư số điểm."""
    boxes = [Box((0.1, 0.0, 0.1), (0.2, 0.2, 0.2))]
    template = tmp_path / "thung.npz"
    template_from_boxes(boxes, "thùng").save(template)
    fixes = measured(SyntheticCamera(distance, 0.05, 8.0, boxes=boxes), template, tmp_path, capsys)
    assert len(fixes) == 3
    for x, y, yaw in fixes:
        assert (x, y) == pytest.approx((distance, 0.05), abs=0.008)
        assert yaw == pytest.approx(8.0, abs=2.5)                  # vật rộng 20 cm: hai mép lệch chưa tới 5 mm


@pytest.mark.parametrize("x, y, yaw", [(2.01, 0.21, 6.0), (1.72, -0.15, -7.0)])
def test_live_finds_a_pallet_between_two_stacks(x, y, yaw, tmp_path, capsys):
    """Chỉ lấy một phần tư số điểm thì hai chồng hàng kề bên được điểm cao hơn pallet thật: đứng ở đây từng không khung
    nào nhận ra pallet."""
    fixes = measured(SyntheticCamera(x, y, yaw, scene="row_load", seed=1), "euro_pallet.npz", tmp_path, capsys)
    assert len(fixes) == 3
    for fix in fixes:
        assert fix[:2] == pytest.approx((x, y), abs=0.015)
        assert fix[2] == pytest.approx(yaw, abs=1.0)


def test_live_docks_a_robot_over_udp(tmp_path, monkeypatch):
    """`live --dock` lái robot giả đúng như khi nối thật: nhận v, ω, chạy, trả odometry 50 Hz.

    Robot dừng ở điểm nằm TRONG pallet, nên đoạn cuối chỉ còn odometry: đọc nó trễ là đi quá đích."""
    from camera3d_docking.cameras.virtual import SyntheticCamera
    from camera3d_docking.core.shapes import PinholeCamera

    udp = [socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2)]
    for u in udp:
        u.bind(("127.0.0.1", 0))
        u.setblocking(False)
    cmd, free = udp
    odom_port = free.getsockname()[1]
    free.close()

    class Robot(SyntheticCamera):
        v = w = 0.0

        def read(self, timeout=2.0):
            while True:
                try:
                    m = json.loads(cmd.recv(4096))
                    self.v, self.w = m["v"], m["w"]
                except OSError:
                    break
            x, y, a = self.robot_pose
            for _ in range(10):                                   # 0.2 s mỗi khung, odometry 50 Hz
                x, y, a = (x + 0.02 * self.v * math.cos(a), y + 0.02 * self.v * math.sin(a),
                           a + 0.02 * self.w)
                cmd.sendto(json.dumps({"x": x + 5, "y": y - 3, "yaw": a}).encode(), ("127.0.0.1", odom_port))
            self.robot_pose = x, y, a
            return super().read(timeout)

    robot = Robot(distance=1.6, lateral=0.1, yaw_deg=0.0, fps=5.0, mount=(0.25, 0.12, 0.0),
                  camera=PinholeCamera.from_hfov(212, 120, 87.0))
    mount = str(tmp_path / "mount.json")
    Mount(0.25, 0.0, 0.12, 0.0, 0.0).save(mount)
    monkeypatch.setattr(live, "open_from_args", lambda a: robot)
    assert live.main(["--dock", "--udp", f"127.0.0.1:{cmd.getsockname()[1]}", "--odom-udp", str(odom_port),
                      "--goal", "0.4", "0", "0", "--mount", mount]) == 0
    cmd.close()
    x, y, a = robot.robot_pose
    assert 0.0 < 1.6 + 0.4 - x < 0.02 and abs(y - 0.1) < 0.005 and abs(math.degrees(a)) < 0.6


def test_robot_calls_an_object_by_its_code():
    """Robot gọi mã vật hoặc bảo dừng: dòng chữ có tổng kiểm tra, hoặc JSON."""
    assert protocol.decode_call(protocol._frame("CALL,P1")) == "P1"
    assert protocol.decode_call('{"dock": "p1"}') == "P1"
    assert protocol.decode_call(protocol._frame("STOP")) == "" == protocol.decode_call('{"dock": ""}')
    for other in ("$CALL,P1*00", protocol._frame("ODOM,1,2,3"), '{"x": 1, "y": 2, "yaw": 0}', '{"dock": null}',
                  "CALL,P1", "{", ""):
        assert protocol.decode_call(other) is None, other
    assert protocol.encode_task("P1", "APPROACH", 85) == protocol._frame("TASK,P1,APPROACH,85")
    assert protocol.encode_task("P1", "FAILED", None) == protocol._frame("TASK,P1,FAILED,0")


def test_calls_arrive_between_odometry():
    pytest.importorskip("serial")
    link = live.Links(serial_port="loop://")
    odom = protocol._frame("ODOM,500,20,-100")
    link.port.write((odom + protocol._frame("CALL,P1") + odom).encode())
    assert len(link.read_odom(10.0)) == 1 and link.take_calls() == ["P1"] and link.take_calls() == []
    link.port.write(protocol._frame("STOP").encode())
    assert link.read_odom(10.1) == [] and link.take_calls() == [""]
    link.close()


def test_live_reads_odometry_and_writes_serial():
    """Serial hai chiều (cổng loop:// của pyserial): dòng $ODOM bị cắt đôi vẫn đọc đúng, và cụm
    dòng tới giữa hai lần đọc được rải đều theo thời gian (dòng cuối là mới nhất)."""
    pytest.importorskip("serial")
    link = live.Links(serial_port="loop://")
    line = protocol._frame("ODOM,500,20,-100").encode()
    link.port.write(line * 3)
    assert link.read_odom(10.0) == [pytest.approx((10.0, 0.5, 0.02, -0.1))]      # tồn từ trước: 1 dòng
    link.port.write(line[:9])
    assert link.read_odom(10.1) == []
    link.port.write(line[9:] + b"hong\n" + line)
    assert link.read_odom(10.3) == [pytest.approx((t, 0.5, 0.02, -0.1)) for t in (10.2, 10.3)]
    link.send(protocol.encode_line(1, FIX), "{}")
    assert link.port.read(200).startswith(b"$DOCK,1,1,1446,")
    link.close()


def test_live_explains_bad_options(capsys):
    assert live.main(["--camera", "replay", "--file", "khong_co.npz"]) == 1
    assert live.main(["--camera", "replay", "--file", "x.npz", "--fps", "5"]) == 1
    out = capsys.readouterr().out
    assert "khong_co.npz" in out and "không nhận tùy chọn" in out


def test_tools_explain_unreadable_files(tmp_path):
    """File mount / template sai: một dòng nói rõ file nào, không phải traceback."""
    bad = tmp_path / "mount.json"
    bad.write_text('{"x": 0.25, "cao": 0.3}', encoding="utf-8")
    for tool, args in ((live, ["--mount", "khong_co.json"]), (live, ["--mount", str(bad)]),
                       (live, ["--template", "khong_co.npz"]),
                       (calibrate_camera, ["--floor-only", "--template", "khong_co.npz"])):
        with pytest.raises(SystemExit, match="Không đọc được --(mount|template)"):
            tool.main(args)


def test_live_survives_broken_serial_port(capsys, monkeypatch):
    serial = pytest.importorskip("serial")
    assert live.main(["--frames", "1", "--serial-out", "CONG_KHONG_CO"]) == 1
    assert "CONG_KHONG_CO" in capsys.readouterr().out

    def unplugged(self, data):
        raise serial.SerialException("đã rút dây")

    monkeypatch.setattr("serial.urlhandler.protocol_loop.Serial.write", unplugged)
    assert live.main(["--frames", "1", "--serial-out", "loop://"]) == 1            # rút dây giữa chừng
    assert "đã rút dây" in capsys.readouterr().out


def test_calibrate_tool_from_camera_and_from_pcd(tmp_path, capsys):
    out = tmp_path / "mount.json"
    yaw = math.radians(8.0)                                                       # vật của camera ảo
    left = (1.8 - 0.4 * math.sin(yaw), 0.10 + 0.4 * math.cos(yaw))
    right = (1.8 + 0.4 * math.sin(yaw), 0.10 - 0.4 * math.cos(yaw))
    corners = [f"{v:.4f}" for v in (*left, *right)]
    assert calibrate_camera.main(["--camera", "synthetic", "--frames", "3", "--corners", *corners,
                                  "-o", str(out)]) == 0
    m = Mount.load(out)
    assert (m.x, m.y, m.z) == pytest.approx((0.25, 0.0, 0.30), abs=0.006)
    assert (m.roll_deg, m.pitch_deg, m.yaw_deg) == pytest.approx((0.0, 10.0, 0.0), abs=0.2)
    assert "static_transform_publisher" in capsys.readouterr().out
    from camera3d_docking.cameras import open_camera

    with open_camera("synthetic", frames=2) as cam:                               # đường ROS: file .pcd
        for k, frame in enumerate(cam):
            P = frame.cloud().reshape(-1, 3)
            write_pcd(tmp_path / f"cloud_{k}.pcd", P[np.isfinite(P).all(axis=1)])
    assert calibrate_camera.main(["--pcd", str(tmp_path / "cloud_*.pcd"), "--object-pose", "1.8", "0.1", "8",
                                  "-o", str(out)]) == 0
    assert abs(Mount.load(out).yaw_deg) < 0.2
    assert calibrate_camera.main(["--camera", "synthetic", "--frames", "2", "--floor-only"]) == 0
    assert "pitch +10.0" in capsys.readouterr().out
    # đo nhầm góc: hai góc cách nhau 1 m trong khi pallet rộng 0.8 m
    assert calibrate_camera.main(["--camera", "synthetic", "--frames", "1", "--corners", "1.8", "0.5",
                                  "1.8", "-0.5"]) == 1


@pytest.fixture(scope="module")
def tpl():
    return Template.load(resolve_template("euro_pallet.npz"))


def test_simulated_scene_holds_the_declared_object():
    """Mô phỏng vào vật khác pallet: xe phải thấy đúng vật đó thì mới chạy."""
    crate = objects.build({"name": "Thùng", "kind": "box", "params": {}})
    left = [sim_docking.simulate(crate.template, obj=(1.6, 0.0, 0.0), goal=(-0.8, 0.0, 0.0), timeout=4.0,
                                 boxes=boxes).log[-1][4] for boxes in (crate.boxes, None)]
    assert left[0] < 0.55 and left[1] == pytest.approx(0.8, abs=0.01)


def test_simulated_camera_can_be_as_noisy_as_a_real_one(tpl):
    """Hình toàn lỗ thì xe phải đứng yên: nhiễu đã chọn thật sự đi vào hình."""
    left = [sim_docking.simulate(tpl, timeout=1.5, cam_fps=5.0, noise=noise).log[-1][4]
            for noise in (None, StereoNoise(holes=1.0))]
    assert left[0] < 1.4 and left[1] == pytest.approx(1.45, abs=0.001)


@pytest.mark.parametrize("way, stop, start", [("fork", -0.35, -2.55), ("wheels", 0.85, -1.35), ("under", 0.45, -1.55),
                                              ("front", -0.40, -1.75)])
def test_simulator_enters_the_way_the_app_does(way, stop, start):
    """``--way``: vật mẫu, xe mẫu, và chỗ dừng, chỗ bắt đầu lấy từ cùng ``plan`` mà ứng dụng dùng."""
    case = sim_docking.dock_case(way, np.random.default_rng(3))
    face = case["obj"][0]
    assert case["goal"][0] == pytest.approx(stop, abs=0.01)
    assert case["start"][0] - face == pytest.approx(start, abs=0.01)
    assert 0.0 < abs(case["start"][1]) <= 0.35 and 0.0 < abs(math.degrees(case["start"][2])) <= 25.0
    assert case["boxes"] and case["fsm_params"].lost_timeout == 3.0 and case["hold"] == dock.HOLD


@pytest.mark.parametrize("side, turn", [(0.32, -15.0), (-0.32, 10.0)])
def test_stopping_in_front_is_straight_even_from_the_worst_start(side, turn):
    """Xe có trễ nên vượt quá đường tâm rồi mới quay lại: phải còn đủ đường để quay lại hết."""
    case = sim_docking.dock_case("front", np.random.default_rng(0))
    r = sim_docking.simulate(**{**case, "start": (case["start"][0], side, math.radians(turn))})
    assert r.state == "DOCKED" and abs(r.lateral_mm) < 5 and abs(r.yaw_deg) < 1.2, (r.lateral_mm, r.yaw_deg)


def test_wheels_under_the_forks_dock_as_straight_as_wheels_behind_them():
    """Tâm xe ở trước camera 0,9 m: camera còn thấy pallet thì còn đo, không đi mò cả mét cuối theo bánh xe."""
    case = sim_docking.dock_case("wheels", np.random.default_rng(0))
    r = sim_docking.simulate(**{**case, "start": (case["start"][0], 0.15, math.radians(10.0)), "seed": 5})
    assert r.state == "DOCKED" and abs(r.lateral_mm) < 2 and abs(r.yaw_deg) < 0.3, (r.lateral_mm, r.yaw_deg)


def test_simulator_reports_a_way_in_from_the_command_line(capsys):
    assert sim_docking.main(["--way", "front", "--runs", "1"]) == 0
    assert "Dừng trước mặt" in (out := capsys.readouterr().out) and "Dock xong 1/1" in out


def test_closed_loop_from_depth_image_to_docked(tpl):
    """Ảnh depth -> pose -> PID -> robot chạy, pallet chở hàng kẹp giữa hai chồng hàng."""
    r = sim_docking.simulate(tpl, scene="row_load", start=(0.0, 0.25, math.radians(-15)), cam_fps=5.0)
    assert r.state == "DOCKED" and r.retries == 0
    assert abs(r.at_entry[0]) < 10 and abs(r.at_entry[1]) < 1.0                   # thẳng hàng từ sớm
    assert abs(r.lateral_mm) < 5 and abs(r.along_mm) < 25 and abs(r.yaw_deg) < 1.0


def test_closed_loop_drives_into_pallet_and_stops_at_goal(tpl):
    """Đích trong pallet, camera thấp giữa hai càng: đoạn cuối mù, không được chạy quá đích."""
    p = FsmParams(align_at=1.0, retreat_distance=1.0)
    r = sim_docking.simulate(tpl, scene="load", start=(-0.3, -0.2, math.radians(10)), goal=(0.5, 0.0, 0.0),
                             cam_mount=(0.25, 0.12, 0.0), cam_fps=5.0, fsm_params=p)
    assert r.state == "DOCKED" and r.retries == 0, r.message
    assert abs(r.along_mm) < 25 and abs(r.lateral_mm) < 10 and abs(r.yaw_deg) < 1.5
