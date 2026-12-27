"""Camera -> tọa độ cho PID và navigation, chạy trực tiếp, KHÔNG cần ROS (Windows và Linux).

  python -m camera3d_docking.tools.live                                     # camera ảo, thử ngay
  python -m camera3d_docking.tools.live --camera realsense --mount mount.json
  ... --udp 127.0.0.1:5005          gửi JSON mỗi khung (mọi tọa độ, m và rad)
  ... --serial-out COM5             gửi dòng $DOCK cho vi điều khiển, nhận lại dòng $ODOM
  ... --odom-udp 5006               nhận odometry của robot: {"x": m, "y": m, "yaw": rad}
  ... --dock                        chạy cả máy trạng thái docking + PID, gửi kèm v, ω
  ... --record ghi.npz              ghi khung depth để phát lại: --camera replay --file ghi.npz
  ... --lidar 3d-16                 lidar thay cho camera: lidar ảo, hoặc --file quet.npz | "*.pcd" | quet.csv
  ... --save-pcd cloud.pcd          lưu cloud cuối (trong base_link) để xem / làm template

Mỗi dòng in ra: vật ở đâu so với robot, còn bao xa tới điểm dừng, lệch ngang và lệch góc bao nhiêu.
Không có odometry thì mất tọa độ ngay khi camera không còn thấy vật (thường ở 0.5 m cuối).
"""
from __future__ import annotations

import argparse
import sys


def load_file(what: str, load, path):
    """Đọc file người dùng chỉ định; hỏng thì dừng với một dòng dễ hiểu thay vì traceback."""
    try:
        return load(path)
    except Exception as ex:  # noqa: BLE001 - thiếu file, sai định dạng, thiếu khóa... đều báo như nhau
        sys.exit(f"[x] Không đọc được {what} {path!r}: {type(ex).__name__}: {ex}")


def image_size(text: str):
    """'848x480' -> (848, 480), cho argparse."""
    width, height = map(int, text.lower().split("x"))
    return width, height


def add_camera_args(ap, default: str = "synthetic") -> None:
    from camera3d_docking.cameras import CAMERAS

    ap.add_argument("--camera", choices=list(CAMERAS), default=default)
    ap.add_argument("--serial", help="số serial khi cắm nhiều camera")
    ap.add_argument("--file", help="file ghi: .npz (replay), .bag/.db3 (realsense)")
    ap.add_argument("--size", type=image_size, metavar="WxH",
                    help="độ phân giải depth, vd 848x480 (mặc định tùy camera)")
    ap.add_argument("--fps", type=int)
    ap.add_argument("--template", default="euro_pallet.npz", help="file .npz hoặc tên template có sẵn")
    ap.add_argument("--stride", type=int, default=1, help="máy yếu: 2, chỉ lấy một nửa số hàng và cột (dễ mất vật hơn)")


def add_lidar_args(ap) -> None:
    from camera3d_docking.core.lidar import MODELS

    ap.add_argument("--lidar", choices=list(MODELS), help="dùng lidar loại này thay cho camera")
    ap.add_argument("--scans", type=int, default=10, help="lidar: gộp bao nhiêu vòng quét gần nhất")


def open_from_args(a):
    from camera3d_docking.cameras import CameraError, open_camera

    if getattr(a, "lidar", None):
        from camera3d_docking.cameras.lidar import LidarFile, SyntheticLidar
        from camera3d_docking.core.lidar import MODELS

        return LidarFile(a.file, MODELS[a.lidar]) if a.file else SyntheticLidar(a.lidar)
    options = {k: v for k, v in (("serial", a.serial), ("file", a.file), ("fps", a.fps)) if v}
    if a.size:
        options["width"], options["height"] = a.size
    try:
        return open_camera(a.camera, **options)
    except TypeError as ex:
        raise CameraError(f"Camera {a.camera!r} không nhận tùy chọn này: {ex}") from ex


class Links:
    """Các đường ra (UDP, serial) và odometry đi vào."""

    def __init__(self, udp=None, serial_port=None, baud: int = 115200, odom_udp=None):
        import socket

        self.udp = self.port = self.odom_sock = None
        if udp:
            host, _, port = udp.rpartition(":")
            self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_to = (host or "127.0.0.1", int(port))
        if odom_udp:
            self.odom_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.odom_sock.bind(("0.0.0.0", odom_udp))
            self.odom_sock.setblocking(False)
        if serial_port:
            from camera3d_docking.cameras.base import import_sdk

            self.port = import_sdk("serial", "pyserial").serial_for_url(serial_port, baud, timeout=0)
        self._rest = b""
        self._read_at = None
        self._calls = []

    def send(self, line: str, text: str) -> None:
        if self.udp:
            self.udp.sendto(text.encode(), self.udp_to)
        if self.port:
            self.port.write(line.encode("ascii"))

    def read_odom(self, now: float) -> list:
        """Mọi odometry vừa tới, không chờ: [(thời điểm, x, y, yaw)].

        Giữa hai lần đọc robot gửi nhiều dòng (50 Hz so với 10-30 khung/s) mà không kèm giờ, nên coi
        như chúng tới cách đều nhau. Lần đọc đầu: bộ đệm còn dữ liệu cũ, chỉ lấy dòng cuối.
        """
        from camera3d_docking.core.protocol import decode_call, decode_odom

        texts = []
        while self.odom_sock:
            try:
                texts.append(self.odom_sock.recv(2048))
            except OSError:                       # hết gói tin (hoặc bên gửi vừa đóng cổng)
                break
        if self.port and self.port.in_waiting:
            *lines, self._rest = (self._rest + self.port.read(self.port.in_waiting)).split(b"\n")
            texts += lines
        texts = [t.decode("utf-8", "replace") for t in texts]
        self._calls += [c for c in map(decode_call, texts) if c is not None]
        poses = [o for o in map(decode_odom, texts) if o]
        last, self._read_at = self._read_at, now
        if last is None:
            last, poses = now, poses[-1:]
        return [(last + (now - last) * k / len(poses), *o) for k, o in enumerate(poses, 1)]

    def take_calls(self) -> list:
        """Mã vật robot vừa gọi, thấy được trong lần ``read_odom`` gần nhất; chuỗi rỗng là bảo dừng."""
        calls, self._calls = self._calls, []
        return calls

    def close(self) -> None:
        for s in (self.udp, self.port, self.odom_sock):
            if s:
                s.close()


def main(argv=None) -> int:
    from camera3d_docking._env import ensure_clean_python

    ensure_clean_python()
    import math
    import time
    from collections import deque

    import numpy as np

    from camera3d_docking.cameras import CameraError
    from camera3d_docking.cameras.lidar import MOUNTS, save_scans
    from camera3d_docking.cameras.virtual import save_recording
    from camera3d_docking.core import protocol
    from camera3d_docking.core.calibration import Mount
    from camera3d_docking.core.control import DockingFSM, DockState, FsmParams
    from camera3d_docking.core.fileio import write_pcd
    from camera3d_docking.core.geometry import transform_points
    from camera3d_docking.core.lidar import MODELS, LidarPipeline
    from camera3d_docking.core.pid import PidController
    from camera3d_docking.core.pipeline import DockingPipeline, OdomBuffer
    from camera3d_docking.core.template import Template, resolve_template

    ap = argparse.ArgumentParser(prog="live", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    add_camera_args(ap)
    add_lidar_args(ap)
    ap.add_argument("--mount", help="file JSON của calibrate_camera (vị trí camera hoặc lidar trên robot)")
    ap.add_argument("--goal", type=float, nargs=3, default=[-0.35, 0.0, 0.0],
                    metavar=("X", "Y", "YAW_DEG"), help="base_link dừng ở đâu so với tâm mặt trước vật")
    ap.add_argument("--staging", type=float, default=1.6, help="điểm chuẩn bị cách mặt vật (m)")
    ap.add_argument("--backward", action="store_true", help="lùi vào vật (camera nhìn ra sau)")
    ap.add_argument("--dock", action="store_true", help="chạy docking: tính v, ω tới khi dừng ở đích")
    ap.add_argument("--udp", metavar="HOST:PORT")
    ap.add_argument("--serial-out", metavar="CỔNG")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--odom-udp", type=int, metavar="PORT")
    ap.add_argument("--record", metavar="FILE.npz", help="ghi tối đa 300 khung (lidar: 100 vòng) cuối")
    ap.add_argument("--save-pcd", metavar="FILE.pcd")
    ap.add_argument("--frames", type=int, default=0, help="dừng sau N khung (0: tới khi Ctrl+C)")
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])

    mount = load_file("--mount", Mount.load, a.mount) if a.mount else MOUNTS[a.lidar] if a.lidar else Mount()
    template = load_file("--template", lambda f: Template.load(resolve_template(f)), a.template)
    if not a.mount and (a.file if a.lidar else a.camera != "synthetic"):
        print(f"[!] Chưa có --mount: đang GIẢ ĐỊNH {'lidar' if a.lidar else 'camera'} ở x={mount.x} z={mount.z}, "
              f"chúc {mount.pitch_deg:.0f}°. Phải khai đúng vị trí thật trước khi tin các tọa độ dưới đây.")
    goal = (a.goal[0], a.goal[1], math.radians(a.goal[2]))
    if a.lidar:
        try:
            pipe = LidarPipeline(template, MODELS[a.lidar], mount, a.scans, goal=goal, staging=a.staging,
                                 backward=a.backward)
        except ValueError as ex:                  # lidar 2D gắn cao hơn vật
            print(f"[x] {ex}")
            return 1
    else:
        pipe = DockingPipeline(template, mount, goal, a.staging, a.backward)
    fsm = None
    if a.dock:
        fsm = DockingFSM(params=FsmParams(backward=a.backward),
                         controller=PidController(backward=a.backward))
    odom, use_odom = OdomBuffer(), bool(a.odom_udp or a.serial_out)
    frames, frame, links = deque(maxlen=100 if a.lidar else 300), None, None
    try:
        with open_from_args(a) as cam:
            links = Links(a.udp, a.serial_out, a.baud, a.odom_udp)
            print(f"{'Lidar' if a.lidar else 'Camera'}: {cam.name}. Ctrl+C để dừng.")
            live = not a.lidar and a.camera not in ("synthetic", "replay") and not a.file
            for n, frame in enumerate(cam):
                now = time.monotonic() if live else frame.stamp
                if a.record:
                    frames.append(frame)
                for o in links.read_odom(now):
                    odom.add(*o)
                t0 = time.perf_counter()
                if a.lidar:                       # lidar cần cả đoạn đường trong lúc quét để khử méo
                    det = pipe.update(frame, odom if use_odom else None)
                else:
                    det = pipe.update(frame, odom.at(frame.stamp) if use_odom else None, a.stride)
                ms = 1000 * (time.perf_counter() - t0)
                now = time.monotonic() if live else frame.stamp
                here = odom.at(now) if use_odom else None
                fix = pipe.coordinates(here, now)
                v = w = 0.0
                if fsm:
                    if fsm.state == DockState.IDLE:
                        fsm.start(now)
                    v, w = fsm.step(now, fix.goal if fix else None, fix.detection_age if fix else None)
                links.send(protocol.encode_line(n, fix, v, w),
                           protocol.encode_json(n, fix, det.status.value, v, w))
                line = f"{n:5d} {det.status.value:<11} {ms:4.0f} ms"
                if fix:
                    e, (x, y, yaw) = fix.error, fix.object
                    line += (f" | vật x={x:+.3f} y={y:+.3f} yaw={math.degrees(yaw):+6.2f}°"
                             f" | còn {e.remaining:+.3f} m, lệch ngang {100 * e.lateral:+5.1f} cm,"
                             f" lệch góc {math.degrees(e.heading):+6.2f}°")
                if fsm:
                    line += f" | {fsm.state.value} v={v:+.2f} ω={w:+.2f}"
                print(line + (f" | {det.message}" if det.status.value != "OK" else ""), flush=True)
                if fsm and fsm.state in (DockState.DOCKED, DockState.FAILED):
                    print(fsm.message)
                    break
                if a.frames and n + 1 >= a.frames:
                    break
    except KeyboardInterrupt:
        pass
    except (CameraError, OSError) as ex:          # OSError: cổng COM hoặc cổng mạng
        print(f"[x] {ex}")
        return 1
    finally:
        if links:
            try:
                links.send(protocol.encode_line(0, None), protocol.encode_json(0, None, "STOPPED"))
            except OSError:
                pass                              # chính đường truyền này vừa hỏng
            links.close()
        if frames:
            (save_scans if a.lidar else save_recording)(a.record, frames)
            print(f"Đã ghi {len(frames)} khung -> {a.record}")
        if a.save_pcd and frame is not None:
            P = frame.cloud().reshape(-1, 3)
            P = transform_points(pipe.T_base_opt, P[np.isfinite(P).all(axis=1)])
            write_pcd(a.save_pcd, P)
            print(f"Đã lưu {len(P)} điểm (base_link) -> {a.save_pcd}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
