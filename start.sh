#!/usr/bin/env bash
# Ubuntu: chạy ứng dụng đo góc lệch trong Docker, đọc thẳng camera cắm USB.
#   ./start.sh                    camera Intel RealSense
#   ./start.sh orbbec oakd        camera hãng khác (kể ra mọi loại cần dùng)
#   BIND=0.0.0.0 ./start.sh       cho máy khác trong mạng mở được giao diện
#   BIND=0.0.0.0 ODOM_PORT=5006 ./start.sh     như trên, và robot gửi được odometry tới cổng UDP này
set -euo pipefail
cd "$(dirname "$0")"

if ! docker compose version >/dev/null 2>&1; then
  echo "[x] Máy chưa có Docker. Cài theo https://docs.docker.com/engine/install/ubuntu/ rồi chạy lại." >&2
  exit 1
fi
if ! docker info >/dev/null 2>&1; then
  echo "[x] Chưa dùng được Docker. Thêm quyền rồi đăng nhập lại: sudo usermod -aG docker $USER" >&2
  exit 1
fi

export CAMERAS="${*:-realsense}"
files=(-f compose.yaml -f compose.usb.yaml)
if [ -n "${ODOM_PORT:-}" ]; then files+=(-f compose.robot.yaml); fi
docker compose "${files[@]}" up -d --build --wait
url="http://localhost:${PORT:-8765}"
echo
echo "Đang chạy. Mở $url"
echo "Dừng:  docker compose stop      Xem lỗi:  docker compose logs -f"
command -v xdg-open >/dev/null && xdg-open "$url" >/dev/null 2>&1 || true
