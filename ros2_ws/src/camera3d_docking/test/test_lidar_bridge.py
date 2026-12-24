"""tools/lidar_bridge.py — đưa vòng quét lidar (topic ROS, file đã ghi, SDK của hãng) vào ứng dụng đo góc."""
import math
import time

import numpy as np
import pytest
from test_camera_bridge import app  # noqa: F401 - ứng dụng đang chạy, chờ dữ liệu gửi tới

from camera3d_docking.cameras import CameraError
from camera3d_docking.cameras.lidar import SyntheticLidar, save_scans
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.lidar import LidarFrame
from camera3d_docking.tools import lidar_bridge as lb

LEVEL = Mount(0.0, 0.0, 0.3, 0.0, 0.0, 0.0)


def test_any_python_sdk_can_send_its_points(app):  # noqa: F811
    lidar, sender = SyntheticLidar("3d-32", 1.6, 0.0, 7.0, mount=LEVEL), lb.Sender(app.url, "3d-32", "Lidar của tôi")
    s = app.engine.state()
    for _ in range(100):
        f = lidar.read()
        sender.send(LidarFrame(f.points, time.monotonic(), f.times))
        time.sleep(0.05)
        if (s := app.engine.state())["status"] == "OK":
            break
    assert s["pose"]["angle_deg"] == pytest.approx(7.0, abs=0.5) and s["camera"]["name"] == "Lidar của tôi"


@pytest.mark.parametrize("extra", [("cường độ",), ("cường độ", "số tia")])
def test_intensity_column_is_not_sent_as_time(app, extra):  # noqa: F811
    """Nhiều thư viện trả thêm cột sau x, y, z."""
    P = np.c_[np.random.default_rng(0).uniform(1.0, 2.0, (50, 3)), np.full((50, len(extra)), 200.0)]
    lb.Sender(app.url, "3d-16", "x").send(LidarFrame(P, time.monotonic()))
    f = app.engine.remote.read()
    assert f.times is None and f.points == pytest.approx(P[:, :3], abs=1e-6)


def test_wrong_kind_is_refused_at_once():
    with pytest.raises(CameraError, match="3d-16"):
        lb.Sender("http://127.0.0.1:1", "vlp16", "x")


def test_recorded_file_is_replayed_into_the_app(app, tmp_path):  # noqa: F811
    lidar = SyntheticLidar("2d", 1.6, 0.0, -9.0, mount=Mount(0.0, 0.0, 0.06, 0.0, 0.0, 0.0), frames=6)
    save_scans(tmp_path / "quet.npz", list(lidar))
    app.engine.update("mount", {"auto": False, "height": 60, "pitch": 0})
    said = []
    lb.replay(app.url, "2d", tmp_path / "quet.npz", frames=40, say=said.append)      # 6 vòng, phát lại tới khi đủ 40
    s = app.wait_ok()
    assert s["pose"]["angle_deg"] == pytest.approx(-9.0, abs=0.5) and s["camera"]["lidar"] == "2d"
    assert said == [f"Đang gửi dữ liệu từ phát lại quet.npz (6 vòng quét) tới {app.url}"]


def test_mistakes_on_the_command_line_are_explained(tmp_path, capsys):
    assert lb.main(["--lidar", "2d", "--file", str(tmp_path / "khong-co.npz")]) == 1
    assert "khong-co.npz" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        lb.main(["--lidar", "2d"])                                        # chưa nói lấy dữ liệu ở đâu
    assert "--topic" in capsys.readouterr().err


def test_ros_topic_is_forwarded():
    """Message của driver -> vòng quét với giờ của máy này; topic của lidar 2D là LaserScan."""
    rclpy = pytest.importorskip("rclpy")
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Header

    class Sent(list):
        send = list.append

    rclpy.init()
    try:
        node, helper, sent = rclpy.create_node("lidar_bridge"), rclpy.create_node("driver"), Sent()
        lb.relay(node, "2d", "scan", sent)
        pub, ex = helper.create_publisher(LaserScan, "scan", 10), SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(helper)
        t0 = time.monotonic()
        while not sent and time.monotonic() - t0 < 10.0:
            stamp = helper.get_clock().now().to_msg()
            pub.publish(LaserScan(header=Header(frame_id="laser", stamp=stamp), angle_min=0.0, angle_max=math.pi / 2,
                                  angle_increment=math.pi / 2, time_increment=0.01, range_min=0.1, range_max=10.0,
                                  ranges=[2.0, 3.0]))
            ex.spin_once(timeout_sec=0.05)
        f = sent[0]
        assert np.asarray(f.points) == pytest.approx(np.array([[2.0, 0.0, 0.0], [0.0, 3.0, 0.0]]), abs=1e-5)
        assert f.planar and abs(time.monotonic() - f.stamp) < 1.0
    finally:
        rclpy.shutdown()
