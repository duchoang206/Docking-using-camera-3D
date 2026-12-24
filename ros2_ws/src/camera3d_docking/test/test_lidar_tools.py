"""Đọc lidar ngoài ROS: lidar ảo, file đã ghi, công cụ live và mô phỏng docking vòng kín."""
import json
import math
import socket

import numpy as np
import pytest

from camera3d_docking.cameras import CameraError
from camera3d_docking.cameras.lidar import LidarFile, SyntheticLidar, save_scans
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.fileio import write_pcd
from camera3d_docking.core.template import Template, resolve_template
from camera3d_docking.tools import benchmark, calibrate_camera, live, sim_docking


def test_recorded_scans_come_back_unchanged(tmp_path):
    lidar = SyntheticLidar("2d", frames=3)
    frames = list(lidar)
    assert len(frames) == 3 and frames[0].planar and frames[1].stamp == pytest.approx(0.05)
    save_scans(tmp_path / "q.npz", frames)
    again = list(LidarFile(tmp_path / "q.npz", lidar.model))
    assert [len(f.points) for f in again] == [len(f.points) for f in frames]
    np.testing.assert_allclose(again[2].points, frames[2].points, atol=1e-5)
    np.testing.assert_allclose(again[2].times, frames[2].times, atol=1e-6)
    assert again[2].stamp == pytest.approx(frames[2].stamp) and again[2].planar


def test_point_files_from_other_programs(tmp_path):
    P = np.array([[1.0, 0.5, -0.2], [2.0, -0.5, 0.1], [3.0, 0.0, 0.0]])
    model = SyntheticLidar("3d-16").model
    for k in range(3):
        write_pcd(tmp_path / f"v{k}.pcd", P + k)
    frames = list(LidarFile(str(tmp_path / "v*.pcd"), model))                 # Windows không tự nở dấu *
    assert len(frames) == 3 and not frames[0].planar and frames[1].stamp == pytest.approx(0.1)
    np.testing.assert_allclose(frames[2].points, P + 2, atol=1e-5)
    np.savetxt(tmp_path / "xyz.txt", P)
    (tmp_path / "lidarview.csv").write_text(
        '"intensity","Points_m_XYZ:0","Points_m_XYZ:1","Points_m_XYZ:2"\n'
        + "\n".join(f"7,{x},{y},{z}" for x, y, z in P), encoding="utf-8")
    (tmp_path / "livox.csv").write_text(
        "Timestamp;X;Y;Z;Reflectivity\n" + "\n".join(f"123;{x};{y};{z};9" for x, y, z in P), encoding="utf-8")
    for name in ("xyz.txt", "lidarview.csv", "livox.csv"):
        (frame,) = LidarFile(tmp_path / name, model)
        np.testing.assert_allclose(frame.points, P, atol=1e-9)


@pytest.mark.parametrize("scale", [1.0, 1000.0])
def test_2d_scan_as_angle_and_distance(tmp_path, scale):
    """Dạng hay gặp của lidar 2D: góc (độ), cự ly (m hoặc mm), có khi thêm cột chất lượng."""
    rows = [(0.0, 1.5), (90.0, 2.0), (180.0, 0.0), (270.0, 1.0)]
    (tmp_path / "rp.txt").write_text("# goc cu_ly chat_luong\n" + "\n".join(f"{a} {r * scale} 47" for a, r in rows))
    (frame,) = LidarFile(tmp_path / "rp.txt", SyntheticLidar("2d").model)
    np.testing.assert_allclose(frame.points, [[1.5, 0, 0], [0, 2, 0], [0, -1, 0]], atol=1e-9)     # 0: không đo được
    assert frame.planar


def test_unreadable_files_say_why(tmp_path):
    model = SyntheticLidar("3d-16").model
    (tmp_path / "rac.csv").write_text("khong,phai,so\na,b,c\n", encoding="utf-8")
    (tmp_path / "rac.npz").write_bytes(b"xxxx")
    for name, word in (("rac.csv", "rac.csv"), ("rac.npz", "rac.npz"), ("khong-co.pcd", "khong-co"), ("a.bag", "PCD")):
        with pytest.raises(CameraError, match=word):
            list(LidarFile(tmp_path / name, model))


def test_live_measures_with_a_lidar(tmp_path, capsys):
    """Lidar ảo -> tọa độ qua UDP; ghi lại rồi đo lại từ file ghi cũng ra như vậy."""
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(5.0)
    udp, rec, pcd = f"127.0.0.1:{rx.getsockname()[1]}", tmp_path / "q.npz", tmp_path / "c.pcd"

    def last(n):
        return [json.loads(rx.recv(4096)) for _ in range(n + 1)][n - 1]

    assert live.main(["--lidar", "2d", "--frames", "8", "--udp", udp, "--record", str(rec), "--save-pcd", str(pcd)]) == 0
    m = last(8)
    assert m["ok"] and m["object"] == pytest.approx([1.8, 0.10, math.radians(8.0)], abs=0.012)
    assert live.main(["--lidar", "2d", "--file", str(rec), "--udp", udp]) == 0
    assert last(8)["object"] == pytest.approx(m["object"], abs=0.002)
    rx.close()
    assert "lệch ngang" in capsys.readouterr().out and pcd.stat().st_size > 1000


def test_benchmark_with_a_lidar(capsys):
    """Cùng bảng như với camera, đo trên các vòng quét ảo; khối đặc cùng cỡ pallet thì không được nhận."""
    assert benchmark.main(["--quick", "--lidar", "2d"]) == 0
    out = capsys.readouterr().out
    assert "Nhận (OK): 6/6, trong đó nhận SAI (lệch > 2 cm hoặc > 2°): 0" in out and "/ vòng quét" in out
    assert benchmark.main(["--quick", "--lidar", "2d", "--scene", "solid"]) == 0
    assert "Nhận (OK): 0/6" in capsys.readouterr().out


@pytest.mark.parametrize("kind", ["2d", "3d-16"])
def test_closed_loop_docking_with_a_lidar(kind):
    """Vòng quét méo vì robot đang chạy -> khử méo, gộp -> pose -> PID -> robot dừng đúng chỗ."""
    tpl = Template.load(resolve_template("euro_pallet.npz"))
    r = sim_docking.simulate(tpl, lidar=kind, start=(0.0, 0.2, math.radians(-10)), scene="row")
    assert r.state == "DOCKED" and r.retries == 0, r.message
    assert abs(r.lateral_mm) < 8 and abs(r.along_mm) < 25 and abs(r.yaw_deg) < 1.0


@pytest.mark.parametrize("kind, mount", [
    ("3d-16", Mount(0.31, -0.08, 0.35, 1.0, 2.0, 3.0)),
    ("3d-32", Mount(-0.20, 0.10, 0.40, 0.0, 0.0, 177.0)),                 # quay lưng: nhìn cả vòng nên vẫn thấy vật
    ("livox", Mount(0.30, 0.05, 0.30, 0.0, 22.0, -2.0)),
    ("2d", Mount(0.28, 0.06, 0.06, 0.0, 0.0, -4.0))])
def test_finds_where_the_lidar_sits_on_the_robot(tmp_path, capsys, kind, mount):
    lidar = SyntheticLidar(kind, 1.6, 0.05, 5.0, mount=mount)
    save_scans(tmp_path / "quet.npz", [lidar.read() for _ in range(30)])
    x, y, yaw = lidar.object_pose
    side = 0.4 * np.array([-math.sin(yaw), math.cos(yaw)])                # hai góc trước, đo bằng thước từ xe
    args = ["--lidar", kind, "--file", str(tmp_path / "quet.npz"), "-o", str(tmp_path / "mount.json"),
            "--corners", *(str(v) for v in (x + side[0], y + side[1], x - side[0], y - side[1]))]
    assert calibrate_camera.main(args + (["--height", "0.06"] if kind == "2d" else [])) == 0
    out, found = capsys.readouterr().out, Mount.load(tmp_path / "mount.json")
    assert "3 lần đo" in out and "static_transform_publisher" in out
    assert (found.x, found.y, found.z) == pytest.approx((mount.x, mount.y, mount.z), abs=0.008)
    assert (found.roll_deg, found.pitch_deg) == pytest.approx((mount.roll_deg, mount.pitch_deg), abs=0.3)
    assert found.yaw_deg == pytest.approx(mount.yaw_deg, abs=0.4)


def test_calibrating_a_2d_lidar_needs_its_height(tmp_path, capsys):
    save_scans(tmp_path / "quet.npz", [SyntheticLidar("2d").read()])
    args = ["--lidar", "2d", "--file", str(tmp_path / "quet.npz"), "--corners", "1.5", "0.4", "1.5", "-0.4"]
    with pytest.raises(SystemExit):
        calibrate_camera.main(args)
    assert "--height" in capsys.readouterr().err
    assert calibrate_camera.main(args + ["--height", "60"]) == 1          # gõ nhầm mm: nói rõ, không báo lỗi lập trình
    assert "[x] Lidar 2D quét ở độ cao 60000 mm" in capsys.readouterr().out
