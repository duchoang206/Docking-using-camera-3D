"""Point cloud từ lidar (3D quay, 3D kiểu Livox, 2D) dùng chung bộ nhận dạng với camera."""
import math
import time
from dataclasses import astuple, replace
from functools import lru_cache

import numpy as np
import pytest

from camera3d_docking.app import objects
from camera3d_docking.core import lidar, shapes as s
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.estimator import Status
from camera3d_docking.core.geometry import T_from_xyz_yaw, inv_T, pose2d, transform_points
from camera3d_docking.core.pipeline import OdomBuffer
from camera3d_docking.core.synthetic import warehouse_clutter

# Livox chỉ nhìn xuống được 7° nên phải gắn chúc xuống 20°. Lidar 2D phải gắn thấp mới quét trúng khối gỗ pallet.
MOUNTS = {"3d-16": Mount(0.0, 0.0, 0.30, 0.0, 0.0, 0.0), "3d-32": Mount(0.0, 0.0, 0.30, 0.0, 0.0, 0.0),
          "livox": Mount(0.0, 0.0, 0.30, 0.0, 20.0, 0.0), "2d": Mount(0.0, 0.0, 0.20, 0.0, 0.0, 0.0)}
LOW = Mount(0.0, 0.0, 0.06, 0.0, 0.0, 0.0)
OBJECTS = {"pallet": ("pallet", {}), "xe day": ("legs", dict(width=600, depth=900, height=900, leg=50)),
           "thung": ("box", dict(width=600, depth=400, height=400)), "tram sac": ("vdock", {}), "ke": ("rack", {})}
WALL = s.Box((6.0, 0.0, 1.5), (0.2, 12.0, 3.0))
ROOM_AHEAD = [WALL, s.Box((1.0, 3.5, 1.5), (12.0, 0.2, 3.0)), s.Box((1.0, -3.5, 1.5), (12.0, 0.2, 3.0))]


@lru_cache
def model(name):
    kind, params = OBJECTS[name]
    return objects.build({"name": name, "kind": kind, "params": params})


def front_of(kind):
    """Chỉ mô phỏng 120° phía trước: các tia sau lưng không ảnh hưởng gì mà tốn gấp ba thời gian."""
    beams = lidar.MODELS[kind]
    return beams if beams.planar else replace(beams, azimuth_range=120.0, rays=beams.rays // 3)


@lru_cache
def pipeline_for(name, kind, *mount):
    return lidar.LidarPipeline(model(name).template, lidar.MODELS[kind], Mount(*mount))


def measure(name, kind, mount, x, y, yaw_deg, scans=10, seed=0, extra=(), boxes=None):
    """Lidar đứng yên quét ``scans`` vòng: (kết quả, sai số dọc mm, ngang mm, góc độ)."""
    m, beams, pipe = model(name), front_of(kind), pipeline_for(name, kind, *astuple(mount))
    pipe.reset()
    scene = s.place_boxes(m.boxes if boxes is None else boxes, x, y, math.radians(yaw_deg)) + [WALL, *extra]
    rng, merge = np.random.default_rng(seed), lidar.ScanBuffer(mount, scans, beams.noise)
    for k in range(scans):
        frame = merge.add(lidar.simulate(beams, mount, scene, stamp=0.1 * k, rng=rng))
    det = pipe.update(frame)
    if det.T_base_obj is None:
        return det, math.nan, math.nan, math.nan
    X = pose2d(det.T_base_obj)
    return det, 1000 * (X[0] - x), 1000 * (X[1] - y), math.degrees(X[2]) - yaw_deg


# ------------------------------------------------------------------ từ số đo thô tới điểm
def test_laser_scan_becomes_points():
    f = lidar.LidarFrame.from_scan([1.0, 2.0, math.inf, math.nan, 0.02, 40.0], angle_min=0.0, angle_step=math.pi / 2,
                                   stamp=5.0, range_min=0.1, range_max=25.0)
    np.testing.assert_allclose(f.points, [[1, 0, 0], [0, 2, 0]], atol=1e-9)
    assert f.stamp == 5.0 and f.planar


@pytest.mark.parametrize("raw, stamp", [
    (np.array([-0.10, -0.04, 0.0], np.float32), 50.0),                             # Velodyne: giây so với giờ của khung
    (np.array([0, 60_000_000, 100_000_000], np.uint32), 50.0),                      # Ouster: nano giây từ đầu vòng
    (np.array([49.90, 49.96, 50.0]) + 1.7e9, 1.7e9 + 50.0),                         # Hesai, RoboSense: giờ tuyệt đối
    ((np.array([49.90, 49.96, 50.0]) + 1.7e9) * 1e9, 1.7e9 + 50.0),                 # Livox: như trên, nano giây
    (np.array([0, 60_000, 100_000], np.uint32), 50.0),                              # micro giây từ đầu vòng
    (np.array([0.0, 60.0, 100.0], np.float32), 50.0),                               # mili giây
    (np.array([49.90, 49.96, 50.0]), 50.0),                                         # mô phỏng: giờ tuyệt đối nhưng nhỏ
    (np.array([49.90, 49.96, 50.0]) + 1.7e9, None),                                 # không biết giờ của khung
    (np.array([49.90, 49.96, 50.0]) + 1.6e9, 1.7e9 + 50.0),                         # đồng hồ lidar chưa chỉnh theo máy tính
])
def test_every_maker_writes_the_time_of_a_point_differently(raw, stamp):
    t = lidar.point_times(raw, stamp)
    np.testing.assert_allclose(np.diff(t), [0.06, 0.04], atol=1e-5)
    assert t[0] == 0.0 or t[-1] == pytest.approx(0.0, abs=1e-5)


def test_meaningless_point_times_are_not_used():
    assert lidar.point_times(np.zeros(5)) is None                                   # có cột giờ nhưng driver bỏ trống
    assert lidar.point_times(np.arange(5)[:0]) is None
    assert lidar.point_times(np.array([0.0, 3.0, 9.0])) is None                     # một vòng quét không thể dài 9 s
    assert lidar.point_times(np.array([0.0, np.nan])) is None


def test_lidar_is_mounted_like_a_camera():
    """Cùng một ``Mount`` cho camera và lidar: x tới trước, y sang trái, z lên."""
    m = Mount(0.25, 0.0, 0.40, 0.0, 0.0, 90.0)
    f = lidar.LidarFrame(np.array([[1.0, 0.0, 0.1]]), stamp=0.0)
    T = m.T_base_optical()
    np.testing.assert_allclose(f.cloud() @ T[:3, :3].T + T[:3, 3], [[0.25, 1.0, 0.5]], atol=1e-6)


def _turning(w, v=0.0):
    """Odometry của robot đang đi ``v`` m/s và quay ``w`` rad/s."""
    odom = OdomBuffer()
    for t in np.arange(-0.2, 0.31, 0.02):
        odom.add(t, v * t, 0.0, w * t)
    return odom


def test_deskew_straightens_a_wall_seen_while_turning():
    """Quay 0.5 rad/s: trong 0.1 s của một vòng quét lidar đã xoay 2.9°, tường cách 3 m bị bẻ cong."""
    mount, odom = Mount(0.3, 0.0, 0.3, 0.0, 0.0, 0.0), _turning(0.5, 0.2)
    wall = [s.Box((3.05, 0.0, 1.0), (0.1, 8.0, 2.0))]
    f = lidar.simulate(lidar.MODELS["3d-16"], mount, wall, stamp=0.1, odom=odom, noise=0.0, floor=False)
    pose = odom.at(0.1)

    def flatness(points):
        x = 0.3 + points[:, 0]                                        # trong base_link lúc 0.1 s
        X = pose[0] + math.cos(pose[2]) * x - math.sin(pose[2]) * points[:, 1]
        return np.abs(X - 3.0).max()

    assert flatness(f.points) > 0.05
    assert flatness(lidar.deskew(f, odom, mount).points) < 0.003


def test_scans_are_merged_along_the_way():
    """Gộp các vòng quét khi robot đang chạy: điểm của vật đứng yên phải trùng nhau; vòng quá cũ thì bỏ."""
    mount = Mount(0.3, 0.0, 0.3, 0.0, 0.0, 0.0)
    buffer = lidar.ScanBuffer(mount, scans=3)
    box = [s.Box((2.05, 0.0, 0.5), (0.1, 1.0, 1.0))]
    for k in range(5):
        x = 0.1 * k
        odom = OdomBuffer()
        odom.add(0.1 * k, x, 0.0, 0.0)
        f = lidar.simulate(lidar.MODELS["3d-16"], mount, box, stamp=0.1 * k, odom=odom, noise=0.0, floor=False)
        merged = buffer.add(f, (x, 0.0, 0.0))
    front = merged.points[np.abs(merged.points[:, 1]) < 0.4]
    np.testing.assert_allclose(front[:, 0], 2.0 - 0.3 - 0.4, atol=1e-6)
    assert merged.stamp == pytest.approx(0.4)
    assert len(np.unique(np.round(front[:, 2], 2))) > 1.8 * len(np.unique(np.round(f.points[:, 2], 2)))  # nhiều hàng hơn


def test_merging_averages_the_noise_away():
    """Nhiễu 1.5 cm mỗi điểm: tường phẳng phải phẳng lại, mà mép vật và nền phía sau không bị trộn vào nhau."""
    mount, model = MOUNTS["3d-16"], lidar.MODELS["3d-16"]
    scene = [s.Box((1.55, 0.0, 0.5), (0.1, 0.5, 1.0)), s.Box((2.05, 0.0, 0.5), (0.1, 3.0, 1.0))]
    rng, buffer = np.random.default_rng(3), lidar.ScanBuffer(mount, scans=10, noise=model.noise)
    for k in range(10):
        f = buffer.add(lidar.simulate(model, mount, scene, 0.1 * k, rng=rng, floor=False, mixed=0.0))
    x = f.points[(np.abs(f.points[:, 1]) < 0.24) & (f.points[:, 0] < 1.75), 0]
    behind = f.points[(np.abs(f.points[:, 1]) > 0.45) & (np.abs(f.points[:, 1]) < 1.0), 0]
    assert np.std(x) < 0.006 and abs(np.mean(x) - 1.5) < 0.002
    assert np.std(behind) < 0.006 and abs(np.mean(behind) - 2.0) < 0.002


def room(name="pallet", x=1.5, y=0.0, yaw_deg=5.0):
    """Vật trong một căn phòng 9 x 8 m."""
    return s.place_boxes(model(name).boxes, x, y, math.radians(yaw_deg)) + [
        WALL, s.Box((-3.0, 0.0, 1.5), (0.2, 12.0, 3.0)), s.Box((0.0, 4.0, 1.5), (12.0, 0.2, 3.0)),
        s.Box((0.0, -4.0, 1.5), (12.0, 0.2, 3.0))]


def path(speed, turn, t1=4.0):
    """Robot đứng yên 0.5 s rồi chạy ``speed`` m/s và quay qua quay lại ``turn`` °/s."""
    odom, x, y, yaw = OdomBuffer(seconds=60.0), 0.0, 0.0, 0.0
    for t in np.arange(-0.2, t1, 0.02):
        go = min(max(t - 0.5, 0.0) / 0.5, 1.0)                         # tăng tốc trong 0.5 s
        yaw += 0.02 * go * math.radians(turn) * math.cos(2.0 * (t - 0.5))
        x, y = x + 0.02 * go * speed * math.cos(yaw), y + 0.02 * go * speed * math.sin(yaw)
        odom.add(t, x, y, yaw)
    return odom


@pytest.mark.parametrize("kind", MOUNTS)
def test_lidar_tells_how_far_the_robot_went(kind):
    """Không có odometry từ bánh xe: khớp vòng quét mới vào các mặt đứng đã thấy là biết robot đã đi tới đâu."""
    mount, beams, rng, truth = MOUNTS[kind], lidar.MODELS[kind], np.random.default_rng(1), path(0.4, 25.0)
    own, errors = lidar.LidarOdometry(mount, beams.noise), []
    for k in range(38):
        t = 0.1 * k
        _, (x, y, yaw) = own.add(lidar.simulate(beams, mount, room(x=3.0), t, truth, rng))
        X = truth.at(t)
        errors.append((math.hypot(x - X[0], y - X[1]), abs(math.degrees(math.remainder(yaw - X[2], 2 * math.pi)))))
    assert truth.at(3.7)[0] > 1.1
    assert np.max(errors, axis=0)[0] < 0.015 and np.max(errors, axis=0)[1] < 0.4, np.max(errors, axis=0)


def test_standing_still_is_exactly_still_even_with_people_around():
    """Đứng yên thì không được trôi theo nhiễu, có người đi qua lại trước mặt cũng vậy."""
    mount, beams, rng = MOUNTS["3d-16"], lidar.MODELS["3d-16"], np.random.default_rng(2)
    own = lidar.LidarOdometry(mount, beams.noise)
    for k in range(15):
        person = s.Box((1.2, -1.0 + 0.12 * k, 0.9), (0.3, 0.5, 1.8))
        assert own.add(lidar.simulate(beams, mount, [*room(), person], 0.1 * k, rng=rng))[1] == (0.0, 0.0, 0.0)


def test_lidar_carried_elsewhere_starts_afresh():
    """Bị che lâu rồi bưng sang chỗ khác: báo là không nối được với các vòng cũ (None), rồi tính lại từ chỗ mới."""
    mount, beams, rng = MOUNTS["3d-16"], lidar.MODELS["3d-16"], np.random.default_rng(3)
    own = lidar.LidarOdometry(mount, beams.noise)
    here, there = room(), s.place_boxes(room(), 2.0, 1.3, math.radians(35.0))
    for k in range(3):
        assert own.add(lidar.simulate(beams, mount, here, 0.1 * k, rng=rng))[1]
    assert own.add(lidar.simulate(beams, mount, there, 0.3, rng=rng))[1] is None
    assert own.add(lidar.simulate(beams, mount, there, 0.4, rng=rng))[1] == (0.0, 0.0, 0.0)


def test_lidar_admits_when_the_surroundings_do_not_tell():
    """Hành lang trơn: hai tường giống hệt nhau dù tiến bao nhiêu. Phải nhận là không biết chứ không đoán."""
    mount, beams, rng = MOUNTS["3d-32"], lidar.MODELS["3d-32"], np.random.default_rng(4)
    own, truth = lidar.LidarOdometry(mount, beams.noise), OdomBuffer()
    for t in np.arange(0.0, 0.6, 0.05):
        truth.add(t, 0.5 * max(0.0, t - 0.1), 0.0, 0.0)                # đứng yên tới 0.1 s rồi chạy 0.5 m/s
    for scene, known in ((room(), True), (CORRIDOR, False)):
        own.reset()
        for t in (0.1, 0.2, 0.3):
            _, x = own.add(lidar.simulate(beams, mount, scene, t, truth, rng))
        assert own.known is known and x == pytest.approx((0.10 if known else 0.0, 0.0, 0.0), abs=0.01)


def test_view_tells_where_the_ray_through_a_place_stopped():
    """Tia thưa: hỏi một chỗ bất kỳ thì biết tia đi sát chỗ đó dừng ở đâu, hoặc không có tia nào đi qua."""
    mount = Mount(0.25, 0.0, 0.40, 0.0, 0.0, 90.0)                     # lidar quay sang trái
    far, near = np.array([2.0, 0.0, 0.0]), np.array([1.0, 0.3, 0.0])
    view = lidar.LidarFrame(np.array([far, near]), stamp=0.0).view(mount.T_base_optical())
    T = mount.T_base_link()
    ask = np.array([0.75 * far, 0.75 * near, [1.5, 0.0, 0.2], 0.75 * far + [0.0, 0.005, 0.0]]) @ T[:3, :3].T + T[:3, 3]
    want = np.array([far, near, [np.nan] * 3, far]) @ T[:3, :3].T + T[:3, 3]
    np.testing.assert_allclose(view.ends(ask), want, atol=1e-9)
    assert view.misses(ask).tolist() == [False, False, True, False]


def test_merging_keeps_up_with_a_spinning_lidar():
    """32 tia, 10 vòng mỗi giây, gộp 10 vòng (576 nghìn điểm): phải xong trước khi vòng sau tới."""
    mount, model = MOUNTS["3d-32"], lidar.MODELS["3d-32"]
    rng, buffer = np.random.default_rng(3), lidar.ScanBuffer(mount, scans=10, noise=model.noise)
    room = [WALL, s.Box((-4.0, 0.0, 1.5), (0.2, 12.0, 3.0)), s.Box((0.0, 4.0, 1.5), (12.0, 0.2, 3.0)),
            s.Box((0.0, -4.0, 1.5), (12.0, 0.2, 3.0))]
    f = lidar.simulate(model, mount, room, rng=rng)
    for k in range(10):
        buffer.add(replace(f, stamp=0.1 * k))
    took = []
    for k in range(10, 15):
        start = time.perf_counter()
        buffer.add(replace(f, stamp=0.1 * k))
        took.append(time.perf_counter() - start)
    assert np.median(took) < model.period, took


# ------------------------------------------------------------------ nhận dạng
@pytest.mark.parametrize("kind", ["3d-16", "3d-32", "livox"])
@pytest.mark.parametrize("x, yaw", [(1.2, 8.0), (2.0, -12.0), (2.8, 0.0)])
def test_3d_lidar_measures_a_pallet(kind, x, yaw):
    det, dx, dy, da = measure("pallet", kind, MOUNTS[kind], x, 0.05, yaw)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 12 and abs(dy) < 12 and abs(da) < 0.8, (dx, dy, da)


@pytest.mark.parametrize("kind", ["3d-16", "3d-32", "livox"])
@pytest.mark.parametrize("name", [n for n in OBJECTS if n != "pallet"])
@pytest.mark.parametrize("x, yaw", [(1.2, 10.0), (2.2, -6.0)])
def test_3d_lidar_measures_every_kind_of_object(kind, name, x, yaw):
    det, dx, dy, da = measure(name, kind, MOUNTS[kind], x, 0.05, yaw)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 12 and abs(dy) < 15 and abs(da) < 1.0, (dx, dy, da)


@pytest.mark.parametrize("name", OBJECTS)
@pytest.mark.parametrize("x, yaw", [(1.0, 10.0), (2.0, -6.0)])
def test_2d_lidar_measures_every_kind_of_object(name, x, yaw):
    """Lidar 2D chỉ thấy một lát cắt ngang: mẫu cũng phải cắt ở đúng độ cao đó."""
    det, dx, dy, da = measure(name, "2d", LOW if name == "pallet" else MOUNTS["2d"], x, 0.05, yaw)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 12 and abs(dy) < 15 and abs(da) < 1.0, (dx, dy, da)


@pytest.mark.parametrize("kind", ["3d-16", "3d-32"])
@pytest.mark.parametrize("x", [2.5, 3.0])
def test_far_box_keeps_its_two_edges(kind, x):
    """Cách 3 m hai điểm liền nhau xa tới 2.6 cm: vẫn là một mặt phẳng liền, không phải nhiều mảnh rộng 2 cm."""
    det, dx, dy, da = measure("thung", kind, MOUNTS[kind], x, 0.05, 6.0)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 10 and abs(dy) < 15 and abs(da) < 0.6, (dx, dy, da)


@pytest.mark.parametrize("kind, name, real, x, y, yaw, seed", [
    ("3d-16", "pallet", "pallet 1 m", 1.109, -0.093, 15.21, 891256963),
    ("3d-16", "xe day", "ke", 1.488, 0.036, 7.35, 927520387), ("3d-16", "xe day", "ke", 1.838, 0.106, 16.37, 381622637),
    ("3d-32", "xe day", "ke", 1.838, 0.106, 16.37, 381622637), ("livox", "xe day", "ke", 1.838, 0.106, 16.37, 381622637)])
def test_rays_going_through_a_solid_part_give_another_object_away(kind, name, real, x, y, yaw, seed):
    """Năm ca từng nhận nhầm: khớp đẹp vào MỘT phần của vật khác, còn ở chỗ đáng lẽ là khối gỗ hay chân xe thì tia
    lidar đi xuyên qua."""
    boxes = s.euro_pallet_boxes(width=1.0) if real == "pallet 1 m" else model(real).boxes
    det, *_ = measure(name, kind, MOUNTS[kind], x, y, yaw, seed=seed, boxes=boxes)
    assert det.status != Status.OK, det.quality


@pytest.mark.parametrize("scans", [1, 10])
@pytest.mark.parametrize("kind", MOUNTS)
def test_solid_box_is_not_a_pallet_for_lidar_either(kind, scans):
    """Tia thưa có lúc không tia nào đi qua hốc càng: khi đó không biết hốc có trống không, phải từ chối."""
    solid, mount = [s.Box((0.6, 0.0, 0.072), (1.2, 0.8, 0.144))], LOW if kind == "2d" else MOUNTS[kind]
    for x in (1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.3, 2.6, 3.0):
        det, *_ = measure("pallet", kind, mount, x, 0.0, 5.0, scans, boxes=solid)
        assert det.status != Status.OK, (x, det.quality)


def test_robot_too_near_the_pallet_is_not_told_to_go_nearer():
    """Cách 0,5 m thì mọi tia lướt qua phía trên hốc càng: phải bảo người dùng đứng lại ở quãng đo được."""
    det, *_ = measure("pallet", "3d-16", MOUNTS["3d-16"], 0.5, 0.0, 5.0)
    assert det.status == Status.LOW_QUALITY and "hốc" in det.message, det.message
    assert "lại gần" not in det.message and "1 đến 2 m" in det.message, det.message


def test_sparse_lidar_measures_the_pallet_at_any_docking_distance():
    """16 tia cách nhau 2°: tới 1.5 m luôn có tia đi qua hốc càng, vật ở chỗ nào cũng phải đo được."""
    for x in np.arange(1.0, 1.51, 0.1):
        det, dx, dy, da = measure("pallet", "3d-16", MOUNTS["3d-16"], float(x), 0.05, -7.0)
        assert det.status == Status.OK, (x, det.message)
        assert abs(dx) < 8 and abs(dy) < 8 and abs(da) < 0.6, (x, dx, dy, da)


def test_empty_space_beside_the_object_is_not_the_edge_of_the_view():
    """Lidar quét 270°. Hai bên kệ là khoảng trống không có điểm nào: mép kệ vẫn là mép thật, không phải bị ảnh cắt."""
    for x, yaw in ((0.75, -4.0), (0.8, 12.0), (0.9, -15.0)):
        det, dx, dy, da = measure("ke", "2d", MOUNTS["2d"], x, -0.06, yaw)
        assert det.status == Status.OK, (x, yaw, det.message)
        assert abs(dx) < 8 and abs(dy) < 8 and abs(da) < 0.5, (dx, dy, da)


@pytest.mark.parametrize("x, y, yaw, seed", [(0.763, -0.111, -3.45, 848149576), (0.675, -0.160, -9.01, 963732713),
                                             (0.852, 0.057, -11.77, 11507919), (0.690, -0.031, 16.34, 382029731)])
def test_slanted_walls_already_fix_the_sideways_position(x, y, yaw, seed):
    """Trạm sạc có vách xiên nên khớp bề mặt đã đúng dưới 1 mm. Căn lại theo hai mép chỉ làm lệch thêm vài mm, đủ để
    phép thử "xoay nhẹ có xấu đi không" báo nhầm là suy biến."""
    det, dx, dy, da = measure("tram sac", "2d", MOUNTS["2d"], x, y, yaw, seed=seed)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 4 and abs(dy) < 3 and abs(da) < 0.6, (dx, dy, da)


def test_2d_lidar_refuses_a_pallet_of_another_width():
    """Pallet thật rộng 1 m, khai báo 0.8 m: khớp vào đâu cũng đẹp nhưng lệch ngang thì sai."""
    det, *_ = measure("pallet", "2d", LOW, 1.4, 0.0, 4.0, boxes=s.euro_pallet_boxes(width=1.0))
    assert det.status != Status.OK


@pytest.mark.parametrize("x, y, yaw, seed", [(1.873, -0.011, 4.93, 603702670), (2.465, 0.103, 0.04, 546945106),
                                             (2.575, 0.159, 5.42, 1003046549), (2.559, -0.248, 4.15, 315132607)])
def test_back_legs_of_a_cart_are_not_taken_for_the_front_legs(x, y, yaw, seed):
    """Bốn ca đã gặp: cách 2-2.5 m mỗi chân chỉ còn 2-3 điểm, hai chân sau được nhận thành hai chân trước nên báo
    xe đẩy ở xa hơn thật đúng 85 cm."""
    det, dx, dy, da = measure("xe day", "2d", MOUNTS["2d"], x, y, yaw, seed=seed)
    assert det.status != Status.OK or (abs(dx) < 15 and abs(dy) < 15 and abs(da) < 1.0), (dx, dy, da)


@pytest.mark.parametrize("kind, name, x, y, yaw, seed, whole", [
    ("3d-32", "xe day", 0.6529, 0.2233, -11.622, 283728679, True), ("3d-32", "xe day", 0.709, 0.1987, -10.24, 65055292, True),
    ("3d-32", "xe day", 0.914, 0.2043, -13.717, 575038364, True), ("3d-32", "ke", 0.4679, -0.2109, 16.19, 467538209, True),
    ("3d-16", "xe day", 0.8359, 0.1984, -19.098, 936334594, True), ("3d-16", "xe day", 0.2421, 0.1982, 14.325, 844254156, False),
    ("3d-16", "ke", 0.2091, -0.1195, -7.734, 475708369, False), ("livox", "ke", 0.1844, -0.0332, -15.419, 775568588, True),
    ("3d-16", "thung", 0.3204, -0.097, 3.408, 156080532, False), ("2d", "xe day", 0.0419, -0.0806, 9.427, 2, False),
    ("2d", "pallet", 0.0523, 0.1949, -5.439, 8, False), ("2d", "ke", 0.170, -0.0166, -18.057, 1043674470, False)])
def test_object_first_seen_up_close_is_never_reported_further_away(kind, name, x, y, yaw, seed, whole):
    """Vừa bật lên thì vật đã ở sát lidar. Mười một ca từng báo OK mà sai: hàng chân sau khớp vào mẫu đẹp như hàng
    trước, nên vật bị báo xa hơn thật đúng một chiều sâu, xe sẽ tông vào. ``whole``: còn thấy đủ mặt trước thì phải
    đo được; không thì phải từ chối."""
    det, dx, dy, da = measure(name, kind, LOW if (kind, name) == ("2d", "pallet") else MOUNTS[kind], x, y, yaw, seed=seed)
    assert det.status != Status.OK or (abs(dx) < 15 and abs(dy) < 15 and abs(da) < 1.0), (dx, dy, da)
    assert (det.status == Status.OK) == whole, det.message


@pytest.mark.parametrize("x, y, yaw, seed", [(0.4157, 0.0849, -11.023, 142411906), (0.4438, -0.0114, -12.345, 258205579), (0.5, 0.0, 0.0, 3)])
def test_box_just_beyond_the_shortest_range_is_measured(x, y, yaw, seed):
    """Lidar 16 tia đo được từ 0.4 m. Vật ở ngay ngoài mức đó thì tia chỉ quét trúng nửa trên mặt thùng, vẫn đủ để đo."""
    det, dx, dy, da = measure("thung", "3d-16", MOUNTS["3d-16"], x, y, yaw, seed=seed)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 10 and abs(dy) < 15 and abs(da) < 1.5, (dx, dy, da)


@pytest.mark.parametrize("name, x, y, yaw, seed", [("ke", 0.53, 0.05, 6.0, 1), ("ke", 0.94, -0.1, -9.0, 2), ("ke", 1.05, 0.1, 12.0, 3),
                                                   ("tram sac", 0.6, 0.1, -8.0, 4), ("tram sac", 1.8, -0.1, 7.0, 5)])
def test_2d_lidar_in_an_empty_yard_still_trusts_what_it_sees(monkeypatch, name, x, y, yaw, seed):
    """Phía sau không có gì nên không biết chỗ nào trống. Kệ có xà ngang liền thì lidar không thể đang ở trong lòng kệ;
    trạm sạc thì có hai vách xiên chỉ khớp ở đúng một chỗ: không có lý do gì để từ chối."""
    monkeypatch.setitem(globals(), "WALL", s.Box((60.0, 0.0, 1.5), (0.2, 1.0, 3.0)))
    det, dx, dy, da = measure(name, "2d", MOUNTS["2d"], x, y, yaw, seed=seed)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 10 and abs(dy) < 15 and abs(da) < 1.0, (dx, dy, da)


@pytest.mark.parametrize("kind, name, x, y, yaw", [("3d-16", "ke", -0.32, -0.06, 3.0), ("3d-32", "ke", -0.3, 0.05, -2.0),
                                                   ("livox", "xe day", -0.67, -0.06, 3.0), ("2d", "xe day", -0.18, 0.02, 4.0)])
def test_switched_on_inside_the_object_nothing_is_reported_ahead(monkeypatch, kind, name, x, y, yaw):
    """Mất điện lúc xe đang nằm trong xe đẩy hay kệ, rồi bật lại: phía trước chỉ còn hai chân sau."""
    monkeypatch.setitem(globals(), "front_of", lidar.MODELS.get)                      # lidar quét cả hai bên và sau lưng
    det, dx, *_ = measure(name, kind, MOUNTS[kind], x, y, yaw, scans=5)
    assert det.status != Status.OK or abs(dx) < 15, (dx, det.quality)


def test_one_leg_does_not_tell_where_the_cart_is(monkeypatch):
    """Một bên bị che, phía sau không có gì: chân phải của xe đẩy khớp vào chân trái của mẫu, lệch ngang 55 cm."""
    monkeypatch.setitem(globals(), "WALL", s.Box((60.0, 0.0, 1.5), (0.2, 1.0, 3.0)))
    det, dx, dy, da = measure("xe day", "3d-16", MOUNTS["3d-16"], 0.3101, -0.0234, 5.734, seed=1069416306)
    assert det.status != Status.OK or (abs(dx) < 15 and abs(dy) < 15), (dx, dy, da)


def test_2d_lidar_refuses_a_cart_with_legs_wider_apart():
    """Xe đẩy thật có chân cách xa hơn khai báo 8 cm: hai chân vẫn nằm trên một đường thẳng nên góc vẫn khớp."""
    real = objects.build({"name": "xe", "kind": "legs", "params": dict(width=680, depth=900, height=900, leg=50)})
    for x in (0.8, 1.4, 2.0):
        det, *_ = measure("xe day", "2d", MOUNTS["2d"], x, 0.0, 4.0, boxes=real.boxes)
        assert det.status != Status.OK, (x, det.quality)


@pytest.mark.parametrize("kind, mount", [("2d", LOW), ("3d-16", MOUNTS["3d-16"]), ("livox", MOUNTS["livox"])])
def test_driving_up_to_the_pallet_never_jumps_to_another_row_of_blocks(kind, mount):
    """Vào sát thì lidar mất hàng khối đầu (quá gần, hoặc nằm dưới tia thấp nhất). Hàng khối thứ hai cách đó
    đúng 53 cm trông y hệt: phải giữ pose cũ theo odometry, không được nhận nhầm."""
    m, beams, rng = model("pallet"), front_of(kind), np.random.default_rng(5)
    pipe, merge = lidar.LidarPipeline(m.template, lidar.MODELS[kind], mount), lidar.ScanBuffer(mount, 5, beams.noise)
    scene, odom, ok = s.place_boxes(m.boxes, 1.8, 0.03, math.radians(3.0)) + [WALL], OdomBuffer(), 0
    for k in range(-10, 90):                                         # 0.2 m/s, 10 vòng quét mỗi giây
        t, x = 0.1 * k, max(0.0, 0.02 * k)
        odom.add(t, x, 0.0, 0.0)
        if k < 0:
            continue
        frame = lidar.deskew(lidar.simulate(beams, mount, scene, t, odom, rng), odom, mount)
        det = pipe.update(merge.add(frame, odom.at(t)), odom.at(t))
        ok += det.status == Status.OK
        fix = pipe.coordinates(odom.at(t), t)
        if k > 5:
            assert fix is not None, (x, det.message)
            assert abs(fix.object[0] + x - 1.8) < 0.03 and abs(fix.object[1] - 0.03) < 0.03, (x, fix.object, det.message)
    assert ok > 40


def test_pallet_already_known_is_followed_past_the_lowest_ray():
    """16 tia, lidar cao 30 cm: dưới 0.95 m tia thấp nhất không còn chui vào hốc càng. Hốc đã được thấy trống từ xa
    rồi thì cứ bám tiếp; còn chưa từng thấy thì vẫn phải từ chối."""
    m, beams, mount, rng = model("pallet"), front_of("3d-16"), MOUNTS["3d-16"], np.random.default_rng(5)
    pipe, merge = lidar.LidarPipeline(m.template, lidar.MODELS["3d-16"], mount), lidar.ScanBuffer(mount, 5, beams.noise)
    scene, odom, near = s.place_boxes(m.boxes, 1.6, 0.03, math.radians(3.0)) + [WALL], OdomBuffer(), []
    for k in range(48):                                              # 0.2 m/s, từ 1.6 m vào tới 0.66 m
        t, x = 0.1 * k, 0.02 * k
        odom.add(t, x, 0.0, 0.0)
        frame = merge.add(lidar.deskew(lidar.simulate(beams, mount, scene, t, odom, rng), odom, mount), odom.at(t))
        if k == 45:                                                  # có người đi ngang, che mất một khung
            hidden = replace(frame, points=frame.points[frame.points[:, 0] > 1.6 - x + 0.3])
            assert pipe.update(hidden, odom.at(t)).status not in (Status.OK, Status.BLIND)
            continue
        det = pipe.update(frame, odom.at(t))
        if 1.6 - x < 0.90:
            near.append(det.status == Status.OK)
    assert np.mean(near) > 0.9, near
    pipe.reset()
    assert pipe.update(frame, odom.at(t)).status != Status.OK        # vừa bật máy đã ở sát: chưa biết hốc có trống không


def test_second_pipeline_for_the_same_object_starts_at_once():
    """Mỗi lần cho xe vào hay dừng xe là dựng lại bộ đo: không được dựng lại lưới tra cứu, mất tới 3 s."""
    t, beams = model("xe day").template, lidar.MODELS["3d-16"]
    grids = [lidar.LidarPipeline(t, beams, MOUNTS["3d-16"]).estimator.nn for _ in range(2)]
    assert grids[0] is grids[1]


def test_flat_lidar_must_be_level():
    """Nghiêng 8° thì ở cách 1,5 m tia quét đã lệch 21 cm: không còn là lát cắt ngang của vật nữa."""
    t, flat = model("pallet").template, lidar.MODELS["2d"]
    for roll, pitch in ((0.0, 8.0), (-9.0, 0.0)):
        with pytest.raises(ValueError, match="nằm ngang"):
            lidar.tuned(t, flat, Mount(0.2, 0.0, 0.06, roll, pitch, 30.0))
    for roll, pitch in ((0.0, 1.0), (180.0, 0.0)):                         # lệch chút do lắp ráp, hoặc gắn treo ngược
        lidar.tuned(t, flat, Mount(0.2, 0.0, 0.06, roll, pitch, 30.0))


def approach(kind, name, gap, start=1.3, end=0.15, speed=0.4, seed=1):
    """Chạy thẳng vào vật có hai chồng hàng kề hai bên, cách ``gap`` m. Trả từng vòng quét: (lidar cách mặt vật bao xa,
    kết quả, sai số mm của phép đo, sai số mm của tọa độ đang phát hoặc None)."""
    m, beams, mount = model(name), front_of(kind), LOW if kind == "2d" else MOUNTS[kind]
    pipe, truth = pipeline_for(name, kind, *astuple(mount)), OdomBuffer(seconds=60.0)
    pipe.reset()
    depth, width, height = np.ptp(m.template.points, axis=0)
    beside = warehouse_clutter("row", start, 0.02, 0.05, depth=max(depth, 0.4), width=width, height=height, gap=gap)
    scene = s.place_boxes(m.boxes, start, 0.02, 0.05) + beside + [WALL]
    for t in np.arange(0.8, 2.05 + (start - end) / speed, 0.05):             # đứng yên một giây rồi mới chạy
        truth.add(t, max(0.0, t - 2.0) * speed, 0.0, 0.0)
    rng, out = np.random.default_rng(seed), []
    for t in np.arange(1.0, 2.0 + (start - end) / speed, 0.1):
        det = pipe.update(lidar.simulate(beams, mount, scene, stamp=t, odom=truth, rng=rng), truth)
        gone = truth.at(t)[0]
        fix = pipe.coordinates(truth.at(t), t)
        here = np.array([start - gone, 0.02])
        out.append((start - gone, det, 1000 * float(np.hypot(*(np.array(pose2d(det.T_base_obj)[:2]) - here)))
                    if det.status == Status.OK else math.nan,
                    1000 * float(np.hypot(*(np.array(fix.object[:2]) - here))) if fix else None))
    return out


@pytest.mark.parametrize("kind, name, gap, end", [("2d", "pallet", 0.05, 0.28), ("3d-16", "thung", 0.06, 0.5),
                                                  ("3d-32", "thung", 0.06, 0.5)])
def test_object_already_measured_is_followed_between_close_neighbours(kind, name, gap, end):
    """Vào gần, khe hở với hàng kề nhìn xiên nên có vài điểm nhiễu rơi vào; cỡ vật thì đã đo được từ xa rồi."""
    seen = [(d, det, e) for d, det, e, _ in approach(kind, name, gap, end=end)]
    lost = [(round(d, 2), det.status.value, det.message) for d, det, _ in seen if det.status != Status.OK]
    assert not lost, lost
    assert max(e for *_, e in seen) < 15.0


@pytest.mark.parametrize("kind", ["3d-16", "3d-32"])
def test_face_closer_than_the_lidar_can_measure_is_never_misplaced(kind):
    """Dưới cự ly nhỏ nhất, giữa mặt thùng không còn điểm nào; hai mép tìm được là của hàng kề bên."""
    for d, det, e, held in approach(kind, "thung", 0.06, start=0.9):
        assert det.status != Status.OK or e < 20.0, (round(d, 2), e)
        assert held is not None and held < 20.0, (round(d, 2), held)          # đoạn cuối đi bằng odometry


@pytest.mark.parametrize("kind, name, y", [("livox", "thung", 0.0), ("2d", "pallet", 0.02), ("3d-16", "pallet", 0.02)])
def test_starting_off_suddenly_without_odometry_does_not_shift_the_object(kind, name, y):
    """Xe vọt đi 0.3 m/s mà lidar tự tính đường đi: vòng quét đầu tiên phải khử méo lại theo tốc độ vừa đo được."""
    m, beams, mount = model(name), front_of(kind), LOW if kind == "2d" else MOUNTS[kind]
    pipe, truth, rng = pipeline_for(name, kind, *astuple(mount)), OdomBuffer(seconds=60.0), np.random.default_rng(4)
    pipe.reset()
    for t in np.arange(-0.2, 3.0, 0.05):
        truth.add(t, 0.3 * max(0.0, t - 1.0), 0.0, 0.0)
    scene, errors = s.place_boxes(m.boxes, 1.6, y, 0.08) + ROOM_AHEAD, []
    for t in np.arange(0.0, 2.6, 0.1):
        det = pipe.update(lidar.simulate(beams, mount, scene, stamp=t, odom=truth, rng=rng))
        if t > 0.35:
            assert det.status == Status.OK, (round(t, 1), det.message)
            errors.append(1000 * math.hypot(det.T_base_obj[0, 3] - (1.6 - truth.at(t)[0]), det.T_base_obj[1, 3] - y))
    assert max(errors) < 20.0, [round(e) for e in errors]


def test_2d_lidar_at_the_nose_of_a_small_robot_measures_until_it_almost_touches():
    """Lidar nằm ngay gốc tọa độ của xe: vật gần hơn 0.25 m vẫn đo, và không bao giờ báo xa hơn thật."""
    for d, det, e, _ in approach("2d", "thung", 0.5, start=0.6, end=0.12, speed=0.2):
        assert d > 0.55 or (det.status == Status.OK and e < 10.0), (round(d, 2), det.status.value, e)


def test_pallet_below_the_lowest_ray_is_held_by_odometry():
    """Livox gắn chúc 20°: cách pallet dưới 0.4 m thì mặt trước nằm dưới tia thấp nhất, mất dấu là bình thường."""
    out = approach("livox", "pallet", 0.05, start=0.9, speed=0.1)
    late = [(round(d, 2), held) for d, *_, held in out if d < 0.85]
    assert all(held is not None and held < 15.0 for _, held in late), late


@pytest.mark.parametrize("kind, mount", [
    ("3d-16", Mount(0.1, 0.05, 0.30, 0.0, 0.0, 180.0)), ("3d-32", Mount(0.1, 0.0, 0.35, 180.0, 0.0, 90.0)),
    ("2d", Mount(0.1, 0.05, 0.06, 180.0, 0.0, 0.0))])
def test_lidar_may_be_turned_or_hung_upside_down(kind, mount):
    """Lidar quay cả vòng: dây ra phía nào, treo ngược hay không thì robot vẫn tiến tới vật ở phía trước."""
    beams, rng = lidar.MODELS[kind], np.random.default_rng(3)
    pipe = lidar.LidarPipeline(model("pallet").template, beams, mount)
    for k in range(10):
        det = pipe.update(lidar.simulate(beams, mount, room(x=1.5, y=0.06, yaw_deg=8.0), 0.1 * k, rng=rng))
    assert det.status == Status.OK, det.message
    x, y, yaw = pipe.coordinates().object
    assert abs(x - 1.5) < 0.008 and abs(y - 0.06) < 0.008 and abs(math.degrees(yaw) - 8.0) < 0.6


def test_lidar_behind_the_robot_centre_measures_an_object_at_the_centre():
    det, dx, dy, dyaw = measure("pallet", "3d-32", Mount(-0.8, 0.0, 0.30), 0.1, 0.05, 4.0, scans=6)
    assert det.status == Status.OK, det.message
    assert abs(dx) < 8 and abs(dy) < 8 and abs(dyaw) < 0.6


def test_lidar_finds_the_object_behind_a_robot_that_backs_in():
    mount, beams, rng = Mount(-0.2, 0.0, 0.30, 0.0, 0.0, 0.0), lidar.MODELS["3d-32"], np.random.default_rng(4)
    pipe = lidar.LidarPipeline(model("pallet").template, beams, mount, backward=True)
    scene = [*s.place_boxes(model("pallet").boxes, -1.7, 0.05, math.radians(175.0)), *room()[-4:]]
    for k in range(6):
        det = pipe.update(lidar.simulate(beams, mount, scene, 0.1 * k, rng=rng))
    assert det.status == Status.OK, det.message
    x, y, yaw = pipe.coordinates().object
    assert abs(x + 1.7) < 0.008 and abs(y - 0.05) < 0.008 and abs(math.degrees(yaw) - 175.0) < 0.6


def test_driving_with_raw_scans_and_odometry_is_one_call():
    """Đưa thẳng từng vòng quét méo và ``OdomBuffer``: khử méo, gộp, đo đều tự làm."""
    m, beams, mount, rng = model("pallet"), lidar.MODELS["3d-32"], MOUNTS["3d-32"], np.random.default_rng(5)
    pipe, odom = lidar.LidarPipeline(m.template, beams, mount, scans=5), OdomBuffer()
    turn = math.radians(20.0)
    for k in range(40):                                              # 0.4 m/s và xoay 20 °/s, qua lại
        t = 0.05 * k
        odom.add(t - 0.05, 0.4 * (t - 0.05), 0.0, turn * math.sin(t - 0.05))
    errors = []
    for k in range(2, 18):
        t = 0.1 * k
        det = pipe.update(lidar.simulate(beams, mount, room(x=2.6, y=0.1, yaw_deg=4.0), t, odom, rng), odom)
        fix = pipe.coordinates(odom.at(t), t)
        if det.status == Status.OK and k > 6:
            errors.append(np.abs(np.array(fix.object_fixed) - (2.6, 0.1, math.radians(4.0))))
    assert len(errors) > 8
    assert np.max(errors, axis=0) == pytest.approx([0.0, 0.0, 0.0], abs=0.02), np.max(errors, axis=0)


def drive(kind, scene, truth, frames, x=2.8, y=0.1, yaw_deg=4.0, seed=6):
    """Robot chạy không có odometry: (bộ đo, sai số [m, m, °] của từng khung đo được)."""
    m, beams, rng = model("pallet"), lidar.MODELS[kind], np.random.default_rng(seed)
    mount = LOW if beams.planar else MOUNTS[kind]
    pipe, errors = lidar.LidarPipeline(m.template, beams, mount), []
    for k in range(frames):
        t = 0.1 * k
        det = pipe.update(lidar.simulate(beams, mount, scene, t, truth, rng))
        if det.status == Status.OK:
            X = truth.at(t) if truth else (0.0, 0.0, 0.0)
            T = inv_T(T_from_xyz_yaw(X[0], X[1], 0.0, X[2])) @ T_from_xyz_yaw(x, y, 0.0, math.radians(yaw_deg))
            e = np.abs(np.array(pipe.coordinates().object) - pose2d(T))
            errors.append((e[0], e[1], math.degrees(e[2])))
    return pipe, np.array(errors)


@pytest.mark.parametrize("kind", ["3d-16", "2d"])
def test_driving_without_odometry_still_merges_scans(kind):
    pipe, errors = drive(kind, room(x=2.8, y=0.1, yaw_deg=4.0), path(0.3, 10.0), 38)
    assert len(errors) > 30 and len(pipe.merge.items) == 10
    assert (errors.max(axis=0) < (0.02, 0.02, 0.8)).all(), errors.max(axis=0)


CORRIDOR = [s.Box((5.0, 1.2, 1.5), (60.0, 0.2, 3.0)), s.Box((5.0, -1.2, 1.5), (60.0, 0.2, 3.0))]


def test_pallet_is_found_between_walls_that_give_many_more_points():
    """Lối đi rộng 2.4 m, pallet cách 2.8 m chỉ có một hàng điểm: tường không được chiếm hết các chỗ đáng thử."""
    for seed in (6, 7, 8):
        det, ex, ey, eyaw = measure("pallet", "3d-16", MOUNTS["3d-16"], 2.8, 0.1, 4.0, seed=seed, extra=CORRIDOR)
        assert det.status == Status.OK, (seed, det.message)
        assert abs(ex) < 15 and abs(ey) < 15 and abs(eyaw) < 1.0, (seed, ex, ey, eyaw)


def test_smooth_corridor_still_allows_measuring_while_standing():
    """Hai bức tường trơn không cho biết robot tiến hay chưa: coi như đứng yên để gộp được các vòng quét."""
    pipe, errors = drive("3d-16", CORRIDOR + s.place_boxes(model("pallet").boxes, 1.8, 0.1, math.radians(4.0)), None, 14,
                         x=1.8)
    assert len(pipe.merge.items) == 10 and len(errors) >= 6
    assert (errors.max(axis=0) < (0.02, 0.02, 1.0)).all(), errors.max(axis=0)


@pytest.mark.parametrize("kind", ["3d-16", "3d-32"])
def test_driving_in_a_smooth_corridor_never_reports_a_stale_place(kind):
    """Đang chạy mà coi như đứng yên thì các vòng gộp kéo vật lùi lại: vòng mới nhất phải phát hiện ra."""
    scene = CORRIDOR + s.place_boxes(model("pallet").boxes, 2.8, 0.1, math.radians(4.0))
    pipe, errors = drive(kind, scene, path(0.3, 10.0), 38)
    assert not len(errors) or errors[:, :2].max() < 0.05, errors.max(axis=0)


def test_object_moved_by_hand_is_followed_at_once():
    """Lidar đứng yên, vật bị dời 30 cm: báo ngay chỗ mới, không pha chỗ cũ vào trong một giây."""
    m, beams, mount, rng = model("pallet"), lidar.MODELS["3d-32"], MOUNTS["3d-32"], np.random.default_rng(8)
    pipe = lidar.LidarPipeline(m.template, beams, mount)
    for k in range(20):
        x, y = (1.5, 0.0) if k < 12 else (1.8, 0.1)
        det = pipe.update(lidar.simulate(beams, mount, room(x=x, y=y), 0.1 * k, rng=rng))
        if det.status == Status.OK:
            X = pipe.coordinates().object
            assert abs(X[0] - x) < 0.03 and abs(X[1] - y) < 0.03, (k, X)
    assert det.status == Status.OK


def test_2d_lidar_above_the_object_says_so():
    """Lidar 2D gắn cao 20 cm không bao giờ thấy pallet cao 14.4 cm."""
    with pytest.raises(ValueError, match="cao"):
        lidar.LidarPipeline(model("pallet").template, lidar.MODELS["2d"], MOUNTS["2d"])
