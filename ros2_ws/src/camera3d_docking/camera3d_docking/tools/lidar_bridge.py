#!/usr/bin/env python3
"""Đưa dữ liệu lidar vào ứng dụng đo góc đang chạy: từ topic ROS 2, từ file đã ghi, hoặc từ chương trình của bạn.

    python -m camera3d_docking.tools.lidar_bridge --lidar 3d-16 --topic /velodyne_points
    python -m camera3d_docking.tools.lidar_bridge --lidar 2d    --topic /scan
    python -m camera3d_docking.tools.lidar_bridge --lidar livox --file "quet_*.pcd"

Loại lidar: 3d-16 và 3d-32 (quay cả vòng, 16 hoặc 32 tia), livox (Mid-360 và tương tự), 2d (chỉ quét một mặt phẳng).
Lidar nào có driver ROS 2 thì chạy driver của hãng rồi dùng --topic. Lidar có thư viện Python thì gửi thẳng:

    from camera3d_docking.core.lidar import LidarFrame
    from camera3d_docking.tools.lidar_bridge import Sender

    sender = Sender("http://127.0.0.1:8765", "3d-16", "Tên lidar")
    sender.send(LidarFrame(points, time.monotonic()))      # points: (N, 3) mét; x tới trước, y sang trái, z lên trên
"""
from __future__ import annotations

import sys

if __name__ == "__main__":
    from camera3d_docking._env import ensure_clean_python

    ensure_clean_python()

import argparse
from functools import partial

import numpy as np

from camera3d_docking.cameras import CameraError
from camera3d_docking.cameras.base import capture_time
from camera3d_docking.cameras.lidar import LidarFile
from camera3d_docking.core.lidar import MODELS
from camera3d_docking.tools.camera_bridge import Link, age_of, run


class Sender(Link):
    """Gửi từng vòng quét (``LidarFrame``) của lidar loại ``kind``."""

    def __init__(self, url: str, kind: str, name: str):
        if kind not in MODELS:
            raise CameraError(f"Không có loại lidar {kind!r}, chỉ nhận {', '.join(MODELS)}")
        super().__init__(url)
        self.kind, self.name = kind, name

    def send(self, frame) -> None:
        P = np.asarray(frame.points)[:, :3]                 # các cột sau là cường độ, số tia... tùy thư viện
        P = P if frame.times is None else np.c_[P, frame.times]
        if len(P):
            self.post("lidar/sweep", {"kind": self.kind, "name": self.name, "columns": P.shape[1], "age": age_of(frame)},
                      P.astype("<f4").tobytes())


def replay(url: str, kind: str, file, **options) -> None:
    """Phát lại file đã ghi theo đúng nhịp quét, hết thì quay lại từ đầu."""
    run(url, ("replay",), opener=lambda _, **__: LidarFile(file, MODELS[kind]),
        sender=lambda url, name: Sender(url, kind, name), **options)


def relay(node, kind: str, topic: str, sender) -> None:
    """Mỗi vòng quét tới trên topic ROS thì gửi đi ngay."""
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan, PointCloud2

    from camera3d_docking.ros.conversions import lidar_frame

    said = []

    def on_sweep(msg):
        frame = lidar_frame(msg)
        # Giờ của ROS -> giờ của máy này; phát lại bag cũ thì coi như vừa quét xong
        frame.stamp = capture_time(node.get_clock().now().nanoseconds * 1e-9 - frame.stamp)
        try:
            sender.send(frame)
            text = f"Đang gửi dữ liệu từ {topic} tới ứng dụng"
        except (ConnectionError, CameraError) as ex:
            text = f"Chưa gửi được tới ứng dụng, đang thử lại. ({ex})"
        if said[-1:] != [text]:
            said.append(text)
            node.get_logger().info(text)

    node.create_subscription(LaserScan if MODELS[kind].planar else PointCloud2, topic, on_sweep, QoSProfile(
        depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT))


def listen(url: str, kind: str, topic: str) -> None:
    import rclpy

    rclpy.init()
    node = rclpy.create_node("lidar_bridge")
    try:
        relay(node, kind, topic, Sender(url, kind, f"lidar trên {topic}"))
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="lidar_bridge", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://127.0.0.1:8765", help="địa chỉ của ứng dụng")
    ap.add_argument("--lidar", choices=list(MODELS), required=True, help="loại lidar")
    source = ap.add_mutually_exclusive_group(required=True)
    source.add_argument("--topic", help="topic ROS 2: PointCloud2 (lidar 3D) hoặc LaserScan (lidar 2D)")
    source.add_argument("--file", help='file đã ghi: .npz, "*.pcd", .csv')
    a = ap.parse_args(argv)
    say = partial(print, flush=True)
    try:
        if a.file:
            LidarFile(a.file, MODELS[a.lidar])              # sai file thì báo ngay, không chờ
            replay(a.url, a.lidar, a.file, say=say)
        else:
            listen(a.url, a.lidar, a.topic)
    except CameraError as ex:
        say(f"[x] {ex}")
        return 1
    except ImportError as ex:
        say(f"[x] Chưa có ROS 2 trong cửa sổ lệnh này ({ex}). Chạy source /opt/ros/jazzy/setup.bash rồi thử lại")
        return 1
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
