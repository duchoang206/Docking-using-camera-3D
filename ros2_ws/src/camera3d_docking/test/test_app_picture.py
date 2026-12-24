"""Ảnh cho giao diện: PNG tự viết bằng zlib, tô màu độ sâu, chiếu nét vẽ lên ảnh."""
import struct
import zlib

import numpy as np
import pytest

from camera3d_docking.app import picture
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.depth import DepthFrame, pixel_rays
from camera3d_docking.core.geometry import inv_T, make_T, transform_points
from camera3d_docking.core.lidar import LidarFrame


def read_png(data: bytes) -> np.ndarray:
    """Đọc lại PNG RGB 8 bit bằng tay để kiểm tra đúng chuẩn (độ dài, CRC, bộ lọc từng hàng)."""
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    k, chunks = 8, {}
    while k < len(data):
        n, kind = struct.unpack(">I4s", data[k:k + 8])
        body = data[k + 8:k + 8 + n]
        assert struct.unpack(">I", data[k + 8 + n:k + 12 + n])[0] == zlib.crc32(kind + body)
        chunks[kind], k = body, k + 12 + n
    w, h, bits, color = struct.unpack(">IIBB", chunks[b"IHDR"][:10])
    assert (bits, color) == (8, 2) and b"IEND" in chunks
    rows = np.frombuffer(zlib.decompress(chunks[b"IDAT"]), np.uint8).reshape(h, 1 + 3 * w)
    assert (rows[:, 0] == 0).all()
    return rows[:, 1:].reshape(h, w, 3)


def test_png_round_trip():
    rgb = np.random.default_rng(0).integers(0, 256, (7, 5, 3), dtype=np.uint8)
    assert (read_png(picture.png(rgb)) == rgb).all()


def test_near_is_brighter_and_missing_depth_is_darkest():
    Z = np.full((40, 60), 1.0, np.float32)
    Z[:, 20:40], Z[:, 40:] = 3.0, 0.0
    light = picture.shade(Z).astype(int).sum(axis=2)
    assert light[20, 10] > light[20, 30] > light[20, 50]
    Z[:, 40:] = np.nan                                           # có camera báo NaN thay vì 0
    assert light[20, 50] == picture.shade(Z).astype(int).sum(axis=2)[20, 50]


def test_projection_matches_the_pinhole_model():
    w, h, fx, fy, cx, cy = 424, 240, 223.0, 224.0, 211.0, 119.0
    frame = DepthFrame(np.ones((h, w), np.float32), pixel_rays(w, h, fx, fy, cx, cy), 0.0)
    P = np.array([[[0.2, -0.1, 1.5], [-0.4, 0.2, 2.0]]])
    uv = picture.project(frame, np.eye(4), P)[0]
    for (u, v), (x, y, z) in zip(uv, P[0]):
        assert u * w == pytest.approx(fx * x / z + cx + 0.5, abs=0.05)      # +0.5: tâm pixel
        assert v * h == pytest.approx(fy * y / z + cy + 0.5, abs=0.05)
    moved = picture.project(frame, make_T(np.eye(3), (0.0, 0.0, 1.0)), P - (0.0, 0.0, 1.0))[0]
    assert moved == pytest.approx(uv)


def test_segments_behind_the_camera_are_cut():
    frame = DepthFrame(np.ones((24, 42), np.float32), pixel_rays(42, 24, 22.0, 22.0, 21.0, 12.0), 0.0)
    out = picture.project(frame, np.eye(4), np.array([
        [[0.0, 0.0, -1.0], [0.1, 0.0, -0.5]],                    # nằm hẳn phía sau: bỏ
        [[0.0, 0.0, -1.0], [0.0, 0.0, 1.0]]]))                   # xuyên qua camera: chỉ giữ phần phía trước
    assert out.shape == (1, 2, 2) and np.isfinite(out).all() and out == pytest.approx(0.5, abs=0.03)


def cloud_picture(points_base, mount=Mount(0.2, 0.1, 0.4, 0.0, 15.0, 30.0)):
    """Hình đám mây của lidar gắn ở ``mount`` (chúc xuống, xoay sang trái) thấy các điểm này."""
    P = transform_points(inv_T(mount.T_base_link()), np.asarray(points_base, float))
    return picture.CloudPicture(LidarFrame(P, 0.0), mount)


def test_lidar_points_and_outline_share_one_viewpoint():
    """Lidar gắn nghiêng, xoay thế nào thì hình vẫn nhìn thẳng về phía trước xe, viền vật nằm đúng trên các điểm."""
    left, right, high = [1.5, 0.4, 0.0], [1.5, -0.4, 0.0], [1.5, 0.0, 0.6]
    view, mount = cloud_picture([left, right, high]), Mount(0.2, 0.1, 0.4, 0.0, 15.0, 30.0)
    w, h = view.size
    rgb = view.rgb()
    lit = (rgb != picture.VOID).any(axis=2)
    assert rgb.shape == (h, w, 3) and rgb.dtype == np.uint8 and 3 <= lit.sum() <= 60
    uv = view.lines(inv_T(mount.T_base_optical()), np.array([[left, right], [right, high]]))
    ends = {"left": uv[0, 0], "right": uv[0, 1], "high": uv[1, 1]}
    assert all(lit[int(v * h), int(u * w)] for u, v in ends.values())
    assert ends["left"][0] < 0.5 < ends["right"][0] and ends["high"][1] < ends["left"][1]


def test_near_lidar_points_are_brighter_and_hide_far_ones():
    near, far = cloud_picture([[1.0, 0.0, 0.0]]).rgb(), cloud_picture([[3.0, 0.0, 0.0]]).rgb()
    assert near.astype(int).sum(axis=2).max() > far[(far != picture.VOID).any(axis=2)].astype(int).sum(axis=1).max()
    both = cloud_picture([[1.0, 0.0, 0.0], [3.0, 0.0, 0.0]])
    u, v = both.lines(inv_T(Mount(0.2, 0.1, 0.4, 0.0, 15.0, 30.0).T_base_optical()),
                      np.array([[[1.0, 0.0, 0.0], [3.0, 0.0, 0.0]]]))[0, 0]
    eye = both.eye                                                # điểm xa nằm ngay sau lưng điểm gần
    hidden = eye + 2.5 * (np.array([1.0, 0.0, 0.0]) - eye)
    same = cloud_picture([hidden, [1.0, 0.0, 0.0]]).rgb()
    w, h = both.size
    assert (same[int(v * h), int(u * w)] == near[int(v * h), int(u * w)]).all()


def test_empty_sweep_gives_an_empty_picture():
    assert (cloud_picture(np.zeros((0, 3))).rgb() == picture.VOID).all()
