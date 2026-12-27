"""core/pipeline.py — khung depth -> tọa độ cho PID và navigation (không ROS)."""
import math

import numpy as np
import pytest

from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core import geometry as g
from camera3d_docking.core import pipeline as pl
from camera3d_docking.core import shapes as s
from camera3d_docking.core import template as tp
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.estimator import EstimatorParams, Status

MOUNT = Mount(0.25, 0.0, 0.30, 0.0, 10.0, 0.0)


@pytest.fixture(scope="module")
def tpl():
    return tp.template_from_boxes(s.euro_pallet_boxes(), "euro_pallet")


def test_coordinates_without_odometry(tpl):
    """Chỉ có camera: tọa độ vật, sai số PID và điểm staging trong base_link."""
    pipe = pl.DockingPipeline(tpl, MOUNT, goal=(-0.35, 0.0, 0.0), staging=1.2)
    assert pipe.coordinates() is None                          # chưa thấy gì
    cam = SyntheticCamera(1.8, 0.10, 8.0, scene="load", frames=2)
    assert pipe.update(cam.read()).status == Status.OK
    assert pipe.update(cam.read()).mode == "track"             # khung sau bám theo khung trước
    fix = pipe.coordinates(now=0.3)
    yaw, c, si = math.radians(8.0), math.cos(math.radians(8.0)), math.sin(math.radians(8.0))
    assert fix.object == pytest.approx((1.8, 0.10, yaw), abs=0.01)
    assert fix.goal == pytest.approx((1.8 - 0.35 * c, 0.10 - 0.35 * si, yaw), abs=0.01)
    assert fix.staging == pytest.approx((1.8 - 1.2 * c, 0.10 - 1.2 * si, yaw), abs=0.012)
    # robot ở gốc: chiếu lên đường vào
    assert fix.error.remaining == pytest.approx(1.8 * c + 0.10 * si - 0.35, abs=0.01)
    assert fix.error.lateral == pytest.approx(1.8 * si - 0.10 * c, abs=0.012)
    assert fix.error.heading == pytest.approx(-yaw, abs=0.01)
    assert fix.age == pytest.approx(0.2) and fix.goal_fixed is None


def test_coordinates_with_odometry_survive_blind_zone(tpl):
    """Có odometry: tọa độ trong odom giữ nguyên khi robot chạy và khi camera không còn thấy vật."""
    pipe = pl.DockingPipeline(tpl, MOUNT)
    cam = SyntheticCamera(2.0, 0.0, 0.0)                       # vật tại (2, 0, 0) trong odom
    for x in (0.0, 0.2, 0.4):
        cam.robot_pose = odom = (x, 0.05, math.radians(3.0))
        assert pipe.update(cam.read(), odom).status == Status.OK
    fix = pipe.coordinates((0.4, 0.05, math.radians(3.0)))
    assert fix.object_fixed == pytest.approx((2.0, 0.0, 0.0), abs=0.01)
    assert fix.staging_fixed == pytest.approx((0.4, 0.0, 0.0), abs=0.015)
    blind = pipe.coordinates((1.5, 0.0, 0.0))                  # chạy tiếp, không có khung mới
    assert blind.object == pytest.approx((0.5, 0.0, 0.0), abs=0.01)
    assert blind.error.remaining == pytest.approx(0.15, abs=0.01)


@pytest.mark.parametrize("behind", [0.45, 0.90])
def test_camera_behind_the_robot_centre_measures_until_it_no_longer_sees(tpl, behind):
    """Xe nâng có bánh dưới càng: tâm xe ở trước camera tới 0,9 m. Mặt pallet đã ngang tâm xe mà camera còn thấy
    trọn thì vẫn phải đo, không được chuyển sang đi mò theo bánh xe."""
    mount = (-behind, 0.40, 15.0)
    pipe = pl.DockingPipeline(tpl, Mount(-behind, 0.0, 0.40, 0.0, 15.0, 0.0))
    cam = SyntheticCamera(1.5 - behind, 0.0, 0.0, mount=mount)
    for gone in (0.0, 0.4, 0.8):                               # camera còn cách mặt pallet 1,5; 1,1; 0,7 m
        cam.robot_pose = odom = (gone, 0.02, math.radians(2.0))
        assert pipe.update(cam.read(), odom).status == Status.OK, gone
        fix = pipe.coordinates(odom)
        assert not fix.blind and fix.object_fixed == pytest.approx((1.5 - behind, 0.0, 0.0), abs=0.01)
    near = pl.DockingPipeline(tpl, Mount(-behind, 0.0, 0.40, 0.0, 15.0, 0.0))
    assert near.update(cam.read()).status == Status.OK          # tìm lại từ đầu ở chỗ đó cũng được


@pytest.mark.parametrize("gap", [0.8, 0.25])
def test_seeing_its_own_forks_does_not_disturb_the_measurement(tpl, gap):
    """Camera ở lưng càng luôn thấy hai càng của chính xe, che một phần pallet khi mũi càng tới gần."""
    pipe = pl.DockingPipeline(tpl, Mount(0.30, 0.0, 0.40, 0.0, 15.0, 0.0))
    x = 0.30 + 1.15 + gap
    cam = SyntheticCamera(x, 0.08, 6.0, mount=(0.30, 0.40, 15.0))
    cam.extra = [s.Box((0.875, side * 0.19, 0.0625), (1.15, 0.16, 0.045)) for side in (-1, 1)]
    for _ in range(3):
        det = pipe.update(cam.read())
    assert det.status == Status.OK, det.message
    assert pipe.coordinates().object == pytest.approx((x, 0.08, math.radians(6.0)), abs=0.008)


def test_rear_camera_backward_docking(tpl):
    """Camera sau, lùi vào pallet: sai số vẫn dương khi chưa tới."""
    mount = Mount(-0.40, 0.0, 0.30, 0.0, 10.0, 180.0)
    pipe = pl.DockingPipeline(tpl, mount, goal=(-0.5, 0.0, 0.0), backward=True)
    cam = SyntheticCamera(1.6, 0.0, 0.0)
    T_front = cam.T_base_optical                               # ảnh chụp bởi camera trước của một robot ảo
    T_ro_obj = g.inv_T(T_front) @ g.T_from_xyz_yaw(1.6, 0.0, 0.0, 0.0)
    expect = g.pose2d(mount.T_base_optical() @ T_ro_obj)
    assert pipe.update(cam.read()).status == Status.OK
    fix = pipe.coordinates()
    assert fix.object[0] == pytest.approx(expect[0], abs=0.01) and fix.object[0] < -1.0
    assert abs(g.wrap_angle(fix.object[2] - math.pi)) < 0.01
    assert fix.error.remaining == pytest.approx(-expect[0] - 0.5, abs=0.01)
    assert abs(fix.error.heading) < 0.01


def test_lost_object_gives_no_stale_coordinates_without_odometry(tpl):
    pipe = pl.DockingPipeline(tpl, MOUNT)
    cam = SyntheticCamera(1.8, 0.0, 0.0)
    pipe.update(cam.read())
    frame = SyntheticCamera(9.0, 0.0, 0.0).read()              # vật ngoài tầm
    frame.stamp = 0.1
    assert pipe.update(frame).status != Status.OK
    assert pipe.coordinates().age == pytest.approx(0.1)        # hỏng một khung: dùng tạm pose vừa đo
    frame.stamp = 0.5
    pipe.update(frame)
    assert pipe.coordinates() is None


def _drive_in(tpl, odometry, mount, step, scene="clean"):
    """Chạy thẳng vào pallet tới khi camera nằm trong pallet; trả [(vị trí robot, trạng thái, pose x)]."""
    pipe = pl.DockingPipeline(tpl, Mount(mount[0], 0.0, mount[1], 0.0, mount[2]), goal=(0.3, 0.0, 0.0))
    cam = SyntheticCamera(1.8, 0.0, 0.0, scene=scene, mount=mount,
                          camera=s.PinholeCamera.from_hfov(212, 120, 87.0))
    out = []
    for x in np.arange(0.9, 2.3, step) - mount[0]:                # camera cách 0.9 m -> đã vào trong 0.5 m
        cam.robot_pose = (float(x), 0.0, 0.0)
        frame = cam.read()
        odom = cam.robot_pose if odometry else None
        det = pipe.update(frame, odom)
        fix = pipe.coordinates(odom)
        out.append((x, det.status, None if fix is None else fix.object[0]))
    return pipe, cam, out


@pytest.mark.parametrize("mount,scene", [((0.25, 0.30, 10.0), "clean"), ((0.25, 0.12, 0.0), "load"),
                                         ((0.80, 0.12, 0.0), "clean")])
def test_second_block_row_is_not_taken_for_the_front(tpl, mount, scene):
    """Càng vào hốc, hàng khối đầu ra khỏi ảnh: phải giữ pose cũ, không nhảy sang hàng thứ hai (0.53 m)."""
    pipe, _, out = _drive_in(tpl, True, mount, 0.05, scene)
    assert out[0][1] == Status.OK
    assert max(abs(x_obj - (1.8 - x)) for x, _, x_obj in out) < 0.01
    assert Status.BLIND in [status for _, status, _ in out]
    assert pipe.estimator.floor_info()["tilt_deg"] < 0.5           # không coi ván đáy pallet là sàn


@pytest.mark.parametrize("step", [0.02, 0.05])
def test_blind_without_odometry_gives_nothing_rather_than_wrong_pose(tpl, step):
    """10 khung/s, robot đi 0.2 và 0.5 m/s. Mất dấu ở gần thì phải im cho tới khi thấy rõ mặt trước."""
    pipe, cam, out = _drive_in(tpl, False, (0.25, 0.12, 0.0), step)
    for x, _, x_obj in out:
        assert x_obj is None or abs(x_obj - (1.8 - x)) < 0.16     # tối đa bằng quãng đi trong 0.3 s
    assert out[-1][2] is None
    cam.robot_pose = (0.1, 0.0, 0.0)                               # lùi ra: nhận lại trong 0.5 s
    assert Status.OK in [pipe.update(cam.read()).status for _ in range(5)]
    assert pipe.coordinates().object[0] == pytest.approx(1.7, abs=0.01)


THINGS = {"pallet": s.euro_pallet_boxes(), "thùng": [s.Box((0.2, 0.0, 0.2), (0.4, 0.6, 0.4))],
          "xe đẩy": [s.Box((0.45, 0.0, 0.875), (0.9, 0.6, 0.05))] + [s.Box((x, y, 0.425), (0.05, 0.05, 0.85))
                                                                   for x in (0.025, 0.875) for y in (-0.275, 0.275)]}


@pytest.mark.parametrize("thing", THINGS)
def test_object_turned_by_hand_close_to_the_camera_is_found_again(thing):
    """Vật cách 1,2 m bị xoay và đẩy đi nhanh tới mức mất dấu: không có odometry cũng phải tự nhận lại, không đòi lùi ra."""
    boxes = THINGS[thing]
    t = tp.template_from_boxes(boxes, thing)
    pipe = pl.DockingPipeline(t, Mount(0.0, 0.0, 0.30, 0.0, 10.0), params=EstimatorParams.for_object(t))
    cam, stamp = SyntheticCamera(1.2, 0.0, 5.0, boxes=boxes, mount=(0.0, 0.30, 10.0)), 0.0
    near = 0.8 * max(t.bounds[1][:2] - t.bounds[0][:2])
    for pose in ((1.2, 0.0, 5.0), (1.15, -0.12, -9.0), (near, 0.05, 6.0), (near + 0.1, -0.05, -6.0)):
        cam.object_pose, cam._still = (*pose[:2], math.radians(pose[2])), None
        for _ in range(8):
            frame, stamp = cam.read(), stamp + 0.1
            frame.stamp = stamp
            det = pipe.update(frame)
            fix = pipe.coordinates()
        assert det.status == Status.OK, (pose, det.message)
        assert fix.object == pytest.approx((*pose[:2], math.radians(pose[2])), abs=0.012)


@pytest.mark.parametrize("thing", ["xe đẩy", "pallet"])
def test_far_legs_are_not_taken_for_the_front_after_driving_in(thing):
    """Không odometry, camera đi thẳng vào lòng vật: hai chân sau giống hệt hai chân trước, thà không báo gì."""
    boxes = THINGS[thing]
    t = tp.template_from_boxes(boxes, thing)
    pipe = pl.DockingPipeline(t, Mount(0.0, 0.0, 0.20, 0.0, 5.0), params=EstimatorParams.for_object(t))
    cam = SyntheticCamera(0.9, 0.0, 0.0, boxes=boxes, mount=(0.0, 0.20, 5.0))
    for k, d in enumerate(np.arange(0.9, -0.45, -0.05)):
        cam.object_pose, cam._still = (float(d), 0.0, 0.0), None
        frame = cam.read()
        frame.stamp = 0.1 * k
        pipe.update(frame)
        fix = pipe.coordinates()
        assert fix is None or abs(fix.object[0] - d) < 0.2, (round(float(d), 2), fix.object)


@pytest.mark.parametrize("yaw,lateral", [(3.6, -0.01), (3.6, 0.0), (-3.0, 0.05)])
def test_wide_box_filling_the_picture_is_not_measured_sideways(yaw, lateral):
    """Thùng rộng 80 cm, camera vào tới 30 cm: hai mép ra khỏi hình thì không biết lệch ngang, không được đoán."""
    boxes, a = [s.Box((0.6, 0.0, 0.45), (1.2, 0.8, 0.9))], math.radians(yaw)
    t = tp.template_from_boxes(boxes, "thùng rộng")
    pipe = pl.DockingPipeline(t, Mount(0.0, 0.0, 0.20, 0.0, 5.0), params=EstimatorParams.for_object(t))
    cam, seen = SyntheticCamera(boxes=boxes, mount=(0.0, 0.20, 5.0), seed=3), 0
    for k, d in enumerate(np.arange(0.95, 0.22, -0.05)):
        cam.object_pose = (d * math.cos(a) + lateral * math.sin(a), d * math.sin(a) - lateral * math.cos(a), a)
        cam._still = None
        frame = cam.read()
        frame.stamp = 0.1 * k
        if pipe.update(frame).status == Status.OK:
            seen += 1
            assert pipe.coordinates().object[:2] == pytest.approx(cam.object_pose[:2], abs=0.03), round(float(d), 2)
    assert seen >= 9


def test_coordinates_expire_when_object_should_be_visible(tpl):
    """Vật bị che ở xa: có odometry cũng chỉ giữ tọa độ trong ``hold`` giây."""
    pipe = pl.DockingPipeline(tpl, MOUNT, hold=1.0)
    cam, hidden = SyntheticCamera(1.8, 0.0, 0.0), SyntheticCamera(9.0, 0.0, 0.0)
    pipe.update(cam.read(), (0.0, 0.0, 0.0))
    frame = hidden.read()
    frame.stamp = 0.5
    pipe.update(frame, (0.0, 0.0, 0.0))
    assert pipe.coordinates((0.0, 0.0, 0.0)).age == pytest.approx(0.5)
    frame.stamp = 1.5
    pipe.update(frame, (0.0, 0.0, 0.0))
    assert pipe.coordinates((0.0, 0.0, 0.0)) is None


def test_odom_buffer_interpolates_at_capture_time():
    buf = pl.OdomBuffer(seconds=1.0)
    assert buf.at(0.0) is None
    buf.add(0.0, 0.0, 0.0, math.radians(179.0))
    buf.add(0.2, 0.1, 0.02, math.radians(-179.0))                  # quay qua ±180°
    x, y, yaw = buf.at(0.1)
    assert (x, y) == pytest.approx((0.05, 0.01)) and abs(abs(math.degrees(yaw)) - 180.0) < 1e-6
    assert buf.at(0.3)[0] == pytest.approx(0.1) and buf.at(1.0) is None     # odometry ngừng gửi
    buf.add(1.5, 0.3, 0.0, 0.0)
    assert len(buf.items) == 1                                     # quên dữ liệu cũ


def cart(height, depth=1.0, width=0.7, leg=0.04, top=0.03):
    posts = [s.Box((x, y, (height - top) / 2), (leg, leg, height - top))
             for x in (leg / 2, depth - leg / 2) for y in ((width - leg) / 2, (leg - width) / 2)]
    return posts + [s.Box((depth / 2, 0.0, height - top / 2), (depth, width, top))]


def one_frame(template, boxes, distance, seed=0):
    """Pose đo được từ MỘT khung hình của camera cao 30 cm, chúc 10°."""
    pipe = pl.DockingPipeline(template, Mount(0.0, 0.0, 0.30, 0.0, 10.0), params=EstimatorParams.for_object(template))
    camera = SyntheticCamera(distance, 0.03, 4.0, frames=1, boxes=boxes, mount=(0.0, 0.30, 10.0), seed=seed)
    return pipe.update(camera.read())


@pytest.mark.parametrize("distance", [0.8, 1.1, 1.5])
def test_tall_object_is_measured_although_its_top_is_above_the_picture(distance):
    """Đỉnh xe nằm ngoài ảnh thì không thấy là phải, không được tính là khớp kém."""
    boxes = cart(1.6)
    template = tp.template_from_boxes(boxes, "xe cao", meta={"open_top": False})
    for seed in range(3):
        det = one_frame(template, boxes, distance, seed)
        assert det.status == Status.OK, (seed, det.message)
        x, y, yaw = g.pose2d(det.T_base_obj)
        assert (x, y) == pytest.approx((distance, 0.03), abs=0.012) and math.degrees(yaw) == pytest.approx(4.0, abs=0.8)


def test_shorter_object_is_not_taken_for_the_tall_one():
    """Còn thấy được chỗ đáng lẽ có vật mà ở đó trống: vẫn phải tính là thiếu."""
    template = tp.template_from_boxes(cart(1.6), "xe cao", meta={"open_top": False})
    for distance in (1.8, 2.3):
        assert one_frame(template, cart(0.6), distance).status != Status.OK
