# Ứng dụng đo góc lệch: bộ nhận dạng và giao diện web. Cách dùng: README.md
FROM python:3.12-slim-bookworm

COPY requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir --root-user-action=ignore --disable-pip-version-check -r /tmp/requirements.txt

# Camera mà container đọc thẳng (chỉ trên Linux): realsense, orbbec, oakd; "none" khi hình được gửi từ ngoài vào.
ARG CAMERAS="realsense"
RUN apt-get update \
 && apt-get install -y --no-install-recommends libusb-1.0-0 libudev1 \
 && rm -rf /var/lib/apt/lists/* \
 && for c in $CAMERAS; do case "$c" in \
      realsense) sdk="pyrealsense2==2.59.2.11152" ;; \
      orbbec) sdk="--no-deps pyorbbecsdk2==2.1.3" ;; \
      oakd) sdk="depthai==3.13.0" ;; \
      none) continue ;; \
      *) echo "Không biết camera $c (chọn: realsense, orbbec, oakd)" >&2; exit 1 ;; \
    esac; pip install --no-cache-dir --root-user-action=ignore --disable-pip-version-check $sdk || exit 1; done

WORKDIR /app
COPY ros2_ws/src/camera3d_docking/camera3d_docking camera3d_docking

ENV HOST=0.0.0.0 PORT=8765 DATA_DIR=/data CAMERAS=$CAMERAS \
    PYTHONUTF8=1 PYTHONUNBUFFERED=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
VOLUME /data
EXPOSE 8765
HEALTHCHECK --interval=30s --timeout=5s --start-period=20s \
  CMD ["python", "-c", "import urllib.request as u; u.urlopen('http://127.0.0.1:8765/api/state', timeout=4)"]
CMD ["python", "-m", "camera3d_docking.app"]
