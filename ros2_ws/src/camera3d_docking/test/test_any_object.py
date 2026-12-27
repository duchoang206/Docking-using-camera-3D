"""Vật bất kỳ: thùng, vật nhỏ, vật mặt phẳng rộng — khai báo kích thước là đo được góc lệch."""
import math

import numpy as np
import pytest

from camera3d_docking.core import estimator as e
from camera3d_docking.core import geometry as g
from camera3d_docking.core import shapes as s
from camera3d_docking.core import synthetic as syn
from camera3d_docking.core import template as tp
from camera3d_docking.core.depth import DepthFrame, pixel_rays


def box(depth, width, height):
    return [s.Box((depth / 2, 0.0, height / 2), (depth, width, height))]


def estimator(boxes, **meta):
    """Không truyền tham số, như lệnh ``live``: bộ nhận dạng phải tự chọn theo cỡ vật. Từng dùng nguyên bộ của pallet
    nên hộp nhỏ không lần nào đo được, còn tủ cao lại bị nhận là cái thùng thấp đã khai."""
    return e.DockPoseEstimator(tp.template_from_boxes(boxes, "vat", meta=meta))


def look(est, boxes, x, y, yaw_deg, seed=0, extra=(), cam_height=0.3, pitch_deg=10.0, framed=False, floor=True):
    """Nhìn ``boxes`` đặt tại (x, y, yaw): (kết quả, sai số dọc mm, ngang mm, góc độ). ``framed``: cho biết giới hạn khung
    hình, như khi chạy với camera thật. ``floor=False``: sàn quá đen nên không có điểm nào."""
    yaw = math.radians(yaw_deg)
    sc = syn.render_scene([(boxes, x, y, yaw)], extra_boxes=extra, noise=s.DepthNoise(),
                          rng=np.random.default_rng(seed), cam_height=cam_height,
                          cam_pitch=math.radians(pitch_deg))
    est.reset()
    view = None
    if framed:
        c, Z = sc["camera"], np.nan_to_num(sc["organized_optical"][..., 2])
        view = DepthFrame(Z, pixel_rays(c.width, c.height, c.fx, c.fy, c.cx, c.cy), 0.0).view(sc["T_base_optical"])
    P = sc["points_base"]
    det = est.process(P if floor else P[P[:, 2] > 0.02], sc["camera_pos_base"], view=view)
    if det.T_base_obj is None:
        return det, 9e9, 9e9, 9e9
    ex, ey, eyaw = g.pose2d(det.T_base_obj)
    dx, dy, c, si = ex - x, ey - y, math.cos(yaw), math.sin(yaw)
    return (det, 1000 * abs(c * dx + si * dy), 1000 * abs(c * dy - si * dx),
            abs(math.degrees(g.wrap_angle(eyaw - yaw))))


POSES = ((1.3, 0.0, 0.0), (1.8, 0.1, 8.0), (1.6, -0.15, -20.0), (1.1, 0.05, 15.0))


@pytest.mark.parametrize("size, lat_mm, yaw_deg", [
    ((0.6, 1.6, 0.8), 8.0, 0.3),            # tủ rộng: mặt phẳng, chỉ hai mép cho biết lệch ngang
    ((0.4, 0.6, 0.4), 8.0, 0.8),            # thùng carton
    ((0.2, 0.3, 0.15), 8.0, 2.0),           # hộp nhỏ
])
def test_flat_box_is_located(size, lat_mm, yaw_deg):
    boxes = box(*size)
    est = estimator(boxes)
    for k, (x, y, yaw) in enumerate(POSES):
        det, along, across, turn = look(est, boxes, x, y, yaw, seed=k)
        assert det.status == e.Status.OK, (x, y, yaw, det.message)
        assert along < 6.0 and across < lat_mm and turn < yaw_deg, (x, y, yaw, along, across, turn)


def test_pallet_keeps_its_tuned_parameters():
    """Bộ tham số đã đo kỹ cho pallet không được đổi khi thêm vật khác."""
    tpl = tp.template_from_boxes(s.euro_pallet_boxes(), "euro_pallet")
    assert e.EstimatorParams.for_object(tpl) == e.EstimatorParams()


def test_box_of_another_width_is_rejected():
    """Khai báo thùng rộng 60 cm mà trước mặt là thùng 45 cm: tâm và góc đo ra không còn ý nghĩa."""
    est = estimator(box(0.4, 0.6, 0.4))
    for width in (0.45, 0.75):
        for k, (x, y, yaw) in enumerate(POSES[:2]):
            det, *_ = look(est, box(0.4, width, 0.4), x, y, yaw, seed=k)
            assert det.status != e.Status.OK, (width, x, y, yaw, det.quality)
            # Hẹp hơn khai báo thì cũng có thể do bị che, do đứng quá gần; chỉ rộng hơn mới là có vật áp sát.
            assert "sai" in det.message and ("bị che" in det.message) == (width < 0.6), det.message


def test_taller_object_is_rejected_unless_things_may_sit_on_top():
    """Tủ cao cùng bề rộng không phải thùng 40 cm; nhưng pallet thì luôn có hàng ở trên."""
    declared, cabinet = box(0.4, 0.6, 0.4), box(0.4, 0.6, 1.5)
    for k, (x, y, yaw) in enumerate(POSES[:2]):
        det, *_ = look(estimator(declared, open_top=False), cabinet, x, y, yaw, seed=k)
        assert det.status != e.Status.OK, det.quality
        det, *_ = look(estimator(declared, open_top=True), cabinet, x, y, yaw, seed=k)
        assert det.status == e.Status.OK, det.message


def test_round_object_has_no_angle():
    """Thùng phuy xoay kiểu gì cũng như nhau: phải nói là không đo được góc, không được bịa số."""
    radius, height, n = 0.29, 0.88, 12
    side, across = 2 * radius * math.sin(math.pi / (2 * n)), 2 * radius * math.cos(math.pi / (2 * n))
    drum = [s.Box((radius, 0.0, height / 2), (across, side, height), k * math.pi / n) for k in range(n)]
    est = estimator(drum)
    for k, (x, y, yaw) in enumerate(POSES):
        det, *_ = look(est, drum, x, y, yaw, seed=k)
        assert det.status != e.Status.OK, det.quality


def test_box_cut_by_the_image_border_is_not_measured_wrong():
    """Một mép vật nằm ngoài ảnh: mép ảnh không phải mép vật."""
    boxes = box(0.5, 1.2, 0.6)
    est = estimator(boxes)
    for k, (x, y, yaw) in enumerate(((0.9, 0.75, 0.0), (1.0, -0.85, 5.0), (0.8, 0.6, -5.0))):
        det, along, across, turn = look(est, boxes, x, y, yaw, seed=k)
        assert det.status != e.Status.OK or (across < 20.0 and turn < 1.0), (x, y, across, turn)


@pytest.mark.parametrize("ahead", [0.10, 0.30])
@pytest.mark.parametrize("side", [-1, 1])
def test_edge_hidden_by_something_in_front_does_not_shift_the_box(ahead, side):
    """Cột, chân người đứng trước mặt thùng che mất vài cm mép: từng báo lệch ngang sai một nửa chỗ bị che (21 mm)."""
    boxes = box(0.4, 0.6, 0.4)
    est = estimator(boxes)
    for hidden in (0.02, 0.04, 0.08):
        inner = (0.3 - hidden) * (1.3 - ahead) / 1.3
        post = s.Box((1.3 - ahead, side * (inner + 0.1), 0.25), (0.02, 0.2, 0.5))
        det, _, across, turn = look(est, boxes, 1.3, 0.0, 0.0, extra=[post], framed=True)
        assert det.status != e.Status.OK or (across < 6.0 and turn < 0.8), (hidden, across, turn)
        assert hidden > 0.05 or det.status == e.Status.OK, (hidden, det.message)


def test_box_that_continues_sideways_is_rejected():
    """Mặt trước kéo dài liền mạch quá mép: hoặc khai báo hẹp hơn thật, hoặc hai thùng áp sát nhau. Cả hai
    trường hợp đều không biết vật bắt đầu từ đâu, nên không được chọn đại một chỗ."""
    est = estimator(box(0.4, 0.6, 0.4))
    for k, (x, y, yaw) in enumerate(POSES):
        twin = s.place_boxes(box(0.4, 0.6, 0.4), 0.0, 0.6, 0.0)
        for extra, scene in ((twin, box(0.4, 0.6, 0.4)), ([], box(0.4, 1.2, 0.4))):
            det, *_ = look(est, scene + extra, x, y, yaw, seed=k)
            assert det.status != e.Status.OK, (x, y, yaw, det.quality)


@pytest.mark.parametrize("others", [
    [s.Box((0.5, 0.0, 1.0), (0.1, 4.0, 2.0))],                                    # tường cách lưng 5 cm
    [s.Box((0.3, sign * 0.76, 0.9), (0.6, 0.8, 1.8)) for sign in (1, -1)],        # hai tủ hai bên cách 6 cm
])
def test_box_is_found_among_other_objects(others):
    boxes = box(0.4, 0.6, 0.4)
    est = estimator(boxes, open_top=False)
    for k, (x, y, yaw) in enumerate(POSES):
        extra = s.place_boxes(others, x, y, math.radians(yaw))
        det, along, across, turn = look(est, boxes, x, y, yaw, seed=k, extra=extra)
        assert det.status == e.Status.OK, (x, y, yaw, det.message)
        assert across < 10.0 and turn < 0.8, (x, y, yaw, across, turn)


def test_uncertainty_of_a_flat_face_comes_from_its_edges():
    """Nhìn thẳng vào mặt phẳng, ICP không biết lệch ngang (σ ~2 cm) nhưng hai mép đo được tới vài mm."""
    for size, x in (((0.6, 1.4, 0.8), 1.8), ((0.05, 0.6, 0.4), 2.0)):
        est = estimator(box(*size))
        for seed in range(3):
            det, _, across, _ = look(est, box(*size), x, 0.0, 0.0, seed=seed)
            assert det.status == e.Status.OK, det.message
            assert det.quality["edges"] == 2 and det.quality["sigma_xy"] < 0.010 and across < 8.0


def legs(depth, width, height, leg=0.05, top=0.03):
    """Bàn, xe đẩy: bốn chân và một mặt phẳng ở trên."""
    posts = [s.Box((x, y, (height - top) / 2), (leg, leg, height - top))
             for x in (leg / 2, depth - leg / 2) for y in ((width - leg) / 2, (leg - width) / 2)]
    return posts + [s.Box((depth / 2, 0.0, height - top / 2), (depth, width, top))]


@pytest.mark.parametrize("x, yaw", [(0.90, 3.0), (0.90, -6.0), (0.88, 0.0)])
def test_rear_legs_are_never_taken_for_the_front(x, yaw):
    """Xe đẩy sát camera: mặt bàn đã ra ngoài ảnh, chỉ còn bốn chân. Khớp nhầm hai chân sau thành hai chân
    trước thì khoảng cách dài hơn thật đúng một chiều sâu xe, robot sẽ đâm vào."""
    boxes = legs(0.9, 0.6, 0.9)
    for seed in range(3):
        det, along, *_ = look(estimator(boxes, open_top=False), boxes, x, 0.02, yaw, seed=seed)
        assert det.status != e.Status.OK or along < 20.0, (along, det.quality)


@pytest.mark.parametrize("kind", ["legs", "tall", "rack", "pallet"])
def test_switched_on_inside_the_object_nothing_is_reported_ahead(kind):
    """Mất điện lúc xe đang nằm trong xe đẩy, kệ hay pallet, rồi bật lại: camera chỉ còn thấy hai chân sau (hàng khối gỗ
    sau). Nhận đó là hai chân trước thì xe sẽ chạy tiếp tới và đâm vào."""
    boxes = {"legs": legs(0.9, 0.6, 0.9), "tall": legs(1.0, 0.7, 1.6, leg=0.04), "rack": s.rack_boxes(),
             "pallet": s.euro_pallet_boxes()}[kind]
    est = estimator(boxes, open_top=False) if kind in ("legs", "tall") else estimator(boxes)
    for seed, (x, y, yaw) in enumerate([(-0.33, -0.18, 0.0), (-0.27, 0.13, -9.6), (-0.18, -0.15, 9.8), (-0.11, 0.13, 6.0),
                                        (0.04, 0.12, -8.5), (0.12, -0.03, 0.0), (0.17, -0.25, -15.0)]):
        det, along, *_ = look(est, boxes, x, y, yaw, seed=seed, framed=True)
        assert det.status != e.Status.OK or along < 20.0, (x, y, yaw, along, det.quality)


@pytest.mark.parametrize("height, pitch", [(0.3, 10.0), (0.6, 15.0)])
def test_rays_through_the_rear_posts_mean_it_is_not_there(height, pitch):
    """Xe nằm trong lòng kệ, chỉ thấy hai cột sau. Nhận đó là hai cột trước thì hai cột sau phải ở xa hơn 82 cm, mà tia nhìn
    lại đi xuyên qua chỗ đó."""
    boxes = s.rack_boxes()
    est = estimator(boxes)
    for seed, (x, y, yaw) in enumerate([(-0.271, 0.133, -9.58), (-0.107, 0.135, 6.08), (-0.326, -0.185, 0.15)]):
        det, along, *_ = look(est, boxes, x, y, yaw, seed=seed, framed=True, cam_height=height, pitch_deg=pitch)
        assert det.status != e.Status.OK or along < 20.0, (x, y, yaw, along, det.quality)


@pytest.mark.parametrize("framed", [True, False])
def test_deck_cut_by_the_image_border_is_not_the_front_edge(framed):
    """Camera ở ngay trên mép pallet: chỉ thấy mặt trên, còn mép trước ở dưới khung hình. Chỗ mặt trên bị khung hình cắt
    trông y như mép trước, nên pallet bị báo xa hơn thật 25 đến 45 cm. Node ROS chỉ có đám mây điểm (``framed=False``)."""
    boxes = s.euro_pallet_boxes()
    est = estimator(boxes)
    for seed, (gap, y, yaw) in enumerate([(-0.18, -0.084, 0.2), (-0.10, 0.0, 0.0), (-0.06, 0.05, 2.0), (-0.02, 0.0, 0.0),
                                          (-0.02, -0.05, 1.0), (0.02, 0.05, -2.0), (0.05, 0.0, 0.0)]):
        det, along, *_ = look(est, boxes, gap, y, yaw, seed=seed, framed=framed)
        assert det.status != e.Status.OK or along < 20.0, (gap, y, yaw, along, det.quality)


@pytest.mark.parametrize("framed", [True, False])
def test_pallet_close_ahead_is_still_measured(framed):
    """Mép trước còn trong hình thì vẫn đo, kể cả khi sàn quá đen nên camera không đo được điểm nào ở sàn."""
    boxes = s.euro_pallet_boxes()
    est = estimator(boxes)
    for seed, (x, y, yaw) in enumerate([(0.40, 0.0, 0.0), (0.50, 0.1, 10.0), (0.60, -0.1, -12.0), (1.2, 0.1, 5.0)]):
        for floor in (True, False):
            det, along, across, turn = look(est, boxes, x, y, yaw, seed=seed, framed=framed, floor=floor)
            assert det.status == e.Status.OK, (x, y, yaw, floor, det.message)
            assert along < 10.0 and across < 10.0 and turn < 0.8, (along, across, turn)


@pytest.mark.parametrize("x", [0.45, 0.40])
def test_box_being_followed_is_not_swapped_for_its_twin_behind(x):
    """Đang bám thùng ở sát, hai mép đã ra ngoài khung hình nên chưa tính được lệch ngang. Thùng y hệt ở phía sau thì
    thấy đủ hai mép: nhảy sang đó là báo còn cách 1,7 m trong khi thùng đang bám chỉ cách vài chục cm."""
    boxes = box(0.4, 0.8, 0.4)
    est = estimator(boxes)
    assert look(est, boxes, 1.0, 0.0, 0.0, seed=1, cam_height=0.8, pitch_deg=25.0)[0].status == e.Status.OK
    sc = syn.render_scene([(boxes, x, 0.0, 0.0)], extra_boxes=s.place_boxes(boxes, 1.7, 0.0, 0.0), cam_height=0.8,
                          noise=s.DepthNoise(), rng=np.random.default_rng(2), cam_pitch=math.radians(25.0))
    det = est.process(sc["points_base"], sc["camera_pos_base"], g.T_from_xyz_yaw(x, 0.0, 0.0, 0.0))
    assert det.status == e.Status.DEGENERATE and det.mode == "track", (det.status, g.pose2d(det.T_base_obj))
    assert abs(det.T_base_obj[0, 3] - x) < 0.02


def test_cart_close_ahead_is_still_measured():
    """Thấy đủ bốn chân thì không có gì mơ hồ, đứng gần cũng phải đo."""
    boxes = legs(0.9, 0.6, 0.9)
    est = estimator(boxes, open_top=False)
    for seed, (x, y, yaw) in enumerate([(0.60, 0.0, 0.0), (0.75, 0.1, 10.0), (0.75, -0.1, -12.0), (1.0, 0.1, 5.0)]):
        det, along, across, turn = look(est, boxes, x, y, yaw, seed=seed, framed=True)
        assert det.status == e.Status.OK, (x, y, yaw, det.message)
        assert along < 10.0 and across < 10.0 and turn < 0.8, (along, across, turn)
