#!/usr/bin/env python3
"""Đọc camera cắm ở máy này rồi chuyển hình vào ứng dụng đang chạy trong Docker.

    python -m camera3d_docking.tools.camera_bridge [--url http://127.0.0.1:8765] [--camera realsense]

Docker trên Windows và macOS không đọc được camera cắm cổng USB, nên phần đọc camera phải chạy ở ngoài.
Trên Ubuntu thì không cần: container đọc thẳng camera (compose.usb.yaml).
"""
from __future__ import annotations

import sys

if __name__ == "__main__":
    from camera3d_docking._env import ensure_clean_python

    ensure_clean_python()

import argparse
import http.client
import json
import threading
import time
import zlib
from urllib.parse import urlencode, urlsplit

import numpy as np

from camera3d_docking.cameras import CAMERAS, LOCAL, CameraError, local_cameras, open_camera, open_first

SCALE = 1e-4                    # mét mỗi đơn vị: mịn 0,1 mm, uint16 chứa được tới 6,55 m


def pack(depth: np.ndarray) -> bytes:
    """Ảnh depth (mét) -> uint16; không đo được hoặc xa quá tầm -> 0."""
    z = np.nan_to_num(depth, posinf=0.0) / SCALE + 0.5
    return np.where(z < 65536, z, 0).astype("<u2").tobytes()


def age_of(frame) -> float:
    """Khung hình hoặc vòng quét được đo cách đây bao nhiêu giây; giờ vô lý thì coi như vừa đo xong."""
    age = time.monotonic() - frame.stamp
    return round(age, 4) if 0 <= age < 1 else 0


class Link:
    """Một kết nối giữ sẵn tới ứng dụng."""

    def __init__(self, url: str):
        u = urlsplit(url if "//" in url else "//" + url)
        self.http = http.client.HTTPConnection(u.hostname, u.port or 80, timeout=5)

    def post(self, path: str, query: dict, body: bytes) -> int:
        """Ném ConnectionError khi chưa nối được, CameraError khi ứng dụng từ chối dữ liệu."""
        try:
            self.http.request("POST", f"/api/{path}?{urlencode(query)}", body, {"Content-Type": "application/octet-stream"})
            r = self.http.getresponse()
            data = r.read()
        except (OSError, http.client.HTTPException) as ex:
            self.http.close()                       # lần gửi sau tự nối lại
            raise ConnectionError(str(ex) or type(ex).__name__) from ex
        if r.status not in (200, 409):
            try:
                reason = json.loads(data)["error"]
            except (ValueError, KeyError, TypeError):
                reason = f"mã {r.status}"
            raise CameraError(f"Ứng dụng không nhận dữ liệu: {reason}")
        return r.status


class Sender(Link):
    """Gửi khung hình của camera. Ứng dụng khởi động lại thì tự giới thiệu lại camera."""

    def __init__(self, url: str, name: str):
        super().__init__(url)
        self.name, self.rays, self.key = name, None, ""

    def send(self, frame) -> None:
        if frame.rays is not self.rays:             # nội tham số đổi thì mã camera đổi theo
            self.rays, self.key = frame.rays, f"{zlib.crc32(np.ascontiguousarray(frame.rays)):08x}"
        h, w = frame.depth.shape
        who = {"key": self.key, "width": w, "height": h}
        shot = ("camera/frame", {**who, "scale": SCALE, "age": age_of(frame)}, pack(frame.depth))
        if self.post(*shot) == 409:
            self.post("camera/hello", {**who, "name": self.name}, self.rays.astype("<f4").tobytes())
            self.post(*shot)


def run(url: str, kinds=LOCAL, options: dict | None = None, opener=open_camera, frames: int = 0, say=print,
        pause=time.sleep, stop: threading.Event | None = None, sender=Sender) -> None:
    """Chuyển hình cho tới khi ``stop`` (hoặc đủ ``frames`` khung). Mất camera, mất ứng dụng thì chờ rồi nối lại.

    ``sender(url, tên)``: cách gửi (lidar: ``lidar_bridge.Sender``)."""
    stop, last, n = stop or threading.Event(), "", 0
    paced = set(kinds) <= {"replay", "synthetic"}    # không phải camera thật: phát theo đúng nhịp đã ghi

    def tell(text: str) -> None:                     # chỉ in khi có gì mới, không in mỗi khung
        nonlocal last
        if text != last:
            last = text
            say(text)

    while not stop.is_set():
        try:
            cam = open_first(kinds, opener, **(options or {}))
        except CameraError as ex:
            tell(f"Chưa thấy camera, đang chờ cắm vào. ({ex})")
            pause(2.0)
            continue
        with cam:
            link, start = sender(url, cam.name), None
            try:
                for frame in cam:
                    if paced:
                        start = time.monotonic() - frame.stamp if start is None else start
                        stop.wait(max(0.0, start + frame.stamp - time.monotonic()))
                    try:
                        link.send(frame)
                        tell(f"Đang gửi dữ liệu từ {cam.name} tới {url}")
                    except ConnectionError:
                        tell(f"Chưa nối được tới ứng dụng ở {url}, đang thử lại.")
                        pause(0.5)
                    n += 1
                    if stop.is_set() or (frames and n >= frames):
                        return
            except CameraError as ex:
                tell(f"{ex}. Đang mở lại camera.")
                pause(1.0)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="camera_bridge", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://127.0.0.1:8765", help="địa chỉ của ứng dụng")
    ap.add_argument("--camera", choices=["auto", *CAMERAS], default="auto", help="auto: tự tìm camera đang cắm")
    ap.add_argument("--serial", help="số serial khi cắm nhiều camera cùng loại")
    ap.add_argument("--file", help="file .npz đã ghi, dùng với --camera replay")
    a = ap.parse_args(argv)
    options = {k: v for k, v in (("serial", a.serial), ("file", a.file)) if v}
    try:
        run(a.url, (local_cameras() or LOCAL) if a.camera == "auto" else (a.camera,), options,
            say=lambda text: print(text, flush=True))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
