"""Chạy ứng dụng: python -m camera3d_docking.app [--port 8765] [--data THƯ_MỤC] [--open]"""
from __future__ import annotations

import argparse
import os
import signal
import sys
from pathlib import Path

PORT = 8765                 # 8080 hay bị chương trình khác chiếm


def main(argv=None) -> int:
    from .._env import ensure_clean_python

    ensure_clean_python()
    from ..cameras import local_cameras
    from .engine import SETTINGS, Engine
    from .server import make_server

    ap = argparse.ArgumentParser(prog="python -m camera3d_docking.app", description="Đo góc lệch của vật bằng camera 3D")
    ap.add_argument("--host", default=os.environ.get("HOST", "127.0.0.1"),
                    help="127.0.0.1: chỉ máy này mở được; 0.0.0.0: mọi máy trong mạng")
    ap.add_argument("--port", type=int, default=int(os.environ.get("PORT", PORT)))
    ap.add_argument("--data", default=os.environ.get("DATA_DIR", str(Path.home() / "do-goc-lech")),
                    help="nơi lưu các vật đã khai báo và cài đặt")
    ap.add_argument("--camera", choices=[k for k, _ in SETTINGS["camera"][0].choices],
                    help="đổi loại camera hoặc lidar khi khởi động")
    ap.add_argument("--open", action="store_true", help="mở trình duyệt luôn")
    a = ap.parse_args(argv)
    engine = Engine(a.data, local=local_cameras())
    if a.camera:
        engine.update("camera", {"kind": a.camera})
    try:
        server = make_server(engine, a.host, a.port)
    except OSError as ex:
        print(f"[x] Không mở được cổng {a.port} ({ex}). Có thể ứng dụng đang chạy sẵn; nếu không, chọn cổng khác, "
              f"ví dụ --port {a.port + 1}")
        return 1
    url = f"http://localhost:{server.server_address[1]}"
    print(f"Đo góc lệch đang chạy tại {url}\nDữ liệu lưu ở {a.data}\nCtrl+C để tắt.", flush=True)
    engine.start()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))       # docker stop
    if a.open:
        import webbrowser

        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        engine.close()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
