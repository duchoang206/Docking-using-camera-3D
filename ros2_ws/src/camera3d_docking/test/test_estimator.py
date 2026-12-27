"""Task 7 — core/estimator.py (+ tools/benchmark.py)"""
import numpy as np
import pytest

from camera3d_docking.core import estimator as e
from camera3d_docking.core import geometry as g
from camera3d_docking.core import shapes as s
from camera3d_docking.core import synthetic as syn
from camera3d_docking.core import template as tp

PALLET = s.euro_pallet_boxes()


@pytest.fixture(scope="module")
def tpl():
    return tp.template_from_boxes(PALLET, "euro_pallet")


@pytest.fixture(scope="module")
def est(tpl):
    return e.DockPoseEstimator(tpl, e.EstimatorParams())


def _render(objects, extra=(), seed=0, pitch_assumed_deg=None):
    sc = syn.render_scene(objects, extra_boxes=extra, noise=s.DepthNoise(),
                          rng=np.random.default_rng(seed))
    if pitch_assumed_deg is not None:  # ngoại tham số sai: robot tưởng camera chúc khác thực tế
        org = sc["organized_optical"].reshape(-1, 3)
        org = org[np.isfinite(org).all(axis=1)]
        T_wrong = s.camera_mount(0.0, 0.3, np.radians(pitch_assumed_deg))
        sc["points_base"] = g.transform_points(T_wrong, org).astype(np.float32)
    return sc


def _err(det, x, y, yaw_deg):
    ex, ey, eyaw = g.pose2d(det.T_base_obj)
    return np.hypot(ex - x, ey - y), abs(np.degrees(g.wrap_angle(eyaw - np.radians(yaw_deg))))


def test_estimator_detects_pallet_from_scratch(est):
    est.reset()
    sc = _render([(PALLET, 1.8, 0.25, np.radians(-12.0))])
    det = est.process(sc["points_base"], camera_pos_base=sc["camera_pos_base"])
    assert det.status == e.Status.OK, det.message
    dpos, dyaw = _err(det, 1.8, 0.25, -12.0)
    assert dpos < 0.015 and dyaw < 1.0
    assert det.mode == "search" and det.cov_xyyaw.shape == (3, 3)


def test_second_estimator_for_the_same_object_starts_at_once(tpl):
    """Lưới tra cứu của vật to dựng mất gần 3 s: dựng lại mỗi lần dừng xe hay đổi cài đặt là ngừng đo từng ấy lâu."""
    first = e.DockPoseEstimator(tpl)
    assert e.DockPoseEstimator(tpl).nn is first.nn
    assert e.DockPoseEstimator(tpl, e.EstimatorParams(nn_resolution=0.03)).nn is not first.nn


def test_estimator_tracking_with_prior(est):
    est.reset()
    sc = _render([(PALLET, 1.5, 0.0, np.radians(5.0))], seed=1)
    prior = g.T_from_xyz_yaw(1.52, 0.02, 0.0, np.radians(6.0))
    det = est.process(sc["points_base"], sc["camera_pos_base"], prior_T_base_obj=prior)
    assert det.status == e.Status.OK and det.mode == "track"
    dpos, dyaw = _err(det, 1.5, 0.0, 5.0)
    assert dpos < 0.01 and dyaw < 0.5
    det_s = est.process(sc["points_base"], sc["camera_pos_base"])
    assert det.timings["total"] < det_s.timings["total"]


def test_estimator_track_falls_back_to_search_on_bad_prior(est):
    est.reset()
    sc = _render([(PALLET, 1.6, -0.2, 0.0)], seed=2)
    bad_prior = g.T_from_xyz_yaw(1.6, 0.6, 0.0, np.radians(20.0))  # lệch 0.8 m
    det = est.process(sc["points_base"], sc["camera_pos_base"], prior_T_base_obj=bad_prior)
    assert det.status == e.Status.OK and det.mode == "search"
    assert _err(det, 1.6, -0.2, 0.0)[0] < 0.015


def test_estimator_empty_and_nan_cloud(est):
    assert est.process(np.zeros((0, 3))).status == e.Status.NO_POINTS
    assert est.process(np.full((100, 3), np.nan)).status == e.Status.NO_POINTS


def test_estimator_not_found_on_wall_only(est):
    est.reset()
    sc = _render([], extra=[s.Box((2.0, 0.0, 1.0), (0.1, 6.0, 2.0))])
    det = est.process(sc["points_base"], sc["camera_pos_base"])
    assert det.status != e.Status.OK


def test_estimator_floor_leveling_corrects_pitch_error(tpl):
    sc = _render([(PALLET, 2.0, 0.1, 0.0)], seed=3, pitch_assumed_deg=12.0)  # thực tế 10°
    det = e.DockPoseEstimator(tpl, e.EstimatorParams(floor_leveling=True)).process(
        sc["points_base"], sc["camera_pos_base"])
    assert det.status == e.Status.OK, det.message
    assert _err(det, 2.0, 0.1, 0.0)[0] < 0.02


def test_estimator_ambiguous_two_pallets(tpl, est):
    est.reset()
    sc = _render([(PALLET, 2.0, 0.65, 0.0), (PALLET, 2.0, -0.65, 0.0)], seed=4)
    det = est.process(sc["points_base"], sc["camera_pos_base"])
    assert det.status == e.Status.AMBIGUOUS, det.message
    left_only = e.DockPoseEstimator(tpl, e.EstimatorParams(roi_min=(0.25, 0.0, 0.03)))
    det2 = left_only.process(sc["points_base"], sc["camera_pos_base"])
    assert det2.status == e.Status.OK, det2.message
    assert abs(det2.T_base_obj[1, 3] - 0.65) < 0.02


@pytest.mark.parametrize("scene,x,y,yaw_deg", [
    ("wall", 1.5, 0.0, 15.0), ("load", 1.5, 0.25, -15.0), ("row", 1.0, 0.0, 30.0),
    ("row_load", 1.5, 0.0, 30.0), ("row_load", 2.0, 0.0, -30.0)])
def test_estimator_correct_in_warehouse_scenes(est, scene, x, y, yaw_deg):
    """Tường sau lưng, hàng chồng bên trên, hàng hai bên: phải nhận và nhận ĐÚNG."""
    est.reset()
    yaw = np.radians(yaw_deg)
    sc = _render([(PALLET, x, y, yaw)], extra=syn.warehouse_clutter(scene, x, y, yaw), seed=7)
    det = est.process(sc["points_base"], sc["camera_pos_base"])
    assert det.status == e.Status.OK, det.message
    dpos, dyaw = _err(det, x, y, yaw_deg)
    assert dpos < 0.015 and dyaw < 1.0


@pytest.mark.parametrize("x,y,yaw_deg", [(1.0, 0.0, 0.0), (1.5, 0.25, 15.0), (2.0, 0.0, -30.0)])
def test_estimator_blocked_on_solid_box(tpl, est, x, y, yaw_deg):
    """Thùng đặc cùng cỡ pallet: càng nâng đâm vào nếu báo OK. max_blocked > 1 thì tắt kiểm tra."""
    est.reset()
    box = s.place_boxes([s.Box((0.6, 0.0, 0.072), (1.2, 0.8, 0.144))], x, y, np.radians(yaw_deg))
    sc = _render([], extra=box, seed=8)
    det = est.process(sc["points_base"], sc["camera_pos_base"])
    assert det.status == e.Status.BLOCKED, (det.status, det.message)
    off = e.DockPoseEstimator(tpl, e.EstimatorParams(quality=e.QualityParams(max_blocked=1.1)))
    assert off.process(sc["points_base"], sc["camera_pos_base"]).status != e.Status.BLOCKED


def test_estimator_rejects_box_posing_as_v_dock():
    """Vách cuối của dock chữ V khớp vào mặt thùng bất kỳ; min_front = 0 thì vẫn mắc lỗi này."""
    tpl = tp.template_from_boxes(s.v_dock_boxes(), "v_dock")
    accepted = {}
    for min_front in (0.25, 0.0):
        est = e.DockPoseEstimator(tpl, e.EstimatorParams(quality=e.QualityParams(min_front=min_front)))
        accepted[min_front] = 0
        for k, (x, yaw_deg) in enumerate(((1.0, -30.0), (1.5, 15.0), (2.0, -15.0), (1.5, 30.0))):
            box = s.place_boxes([s.Box((0.6, 0.0, 0.5), (1.2, 0.8, 1.0))], x, 0.0, np.radians(yaw_deg))
            est.reset()
            sc = _render([], extra=box, seed=20 + k)
            det = est.process(sc["points_base"], sc["camera_pos_base"])
            accepted[min_front] += det.status == e.Status.OK
    assert accepted[0.25] == 0 and accepted[0.0] >= 1


def test_estimator_rejects_rack_posing_as_pallet(est):
    """Một chân kệ + mép dưới dầm (cao 15 cm) trông giống một góc pallet, nhưng 'pallet' đó lơ lửng 2 cm."""
    for yaw_deg in (0.0, 15.0):
        est.reset()
        sc = _render([(s.rack_boxes(), 1.5, 0.25, np.radians(yaw_deg))], seed=9)
        det = est.process(sc["points_base"], sc["camera_pos_base"])
        assert det.status != e.Status.OK, det.quality


def test_estimator_rejects_pallet_wider_than_template(tpl, monkeypatch):
    """Pallet thật rộng 0.9-1.0 m, mẫu 0.8 m: vẫn khớp đẹp nhưng mẫu có thể nằm lệch hẳn sang một bên. Tắt câu hỏi tia đi
    xuyên qua (nó cũng chặn được việc này ở lần nhìn đầu) để chắc rằng riêng việc so bề rộng đã đủ chặn."""
    monkeypatch.setattr(e.DockPoseEstimator, "_one_row_off", lambda *_: False)
    worst = {}
    for limit in (0.05, 9.0):
        est = e.DockPoseEstimator(tpl, e.EstimatorParams(quality=e.QualityParams(max_extra_width=limit)))
        worst[limit] = 0.0
        for k, (width, x, yaw_deg) in enumerate(((0.9, 1.5, 0.0), (0.9, 2.0, 15.0), (1.0, 1.5, 15.0),
                                                 (1.0, 2.0, 0.0))):
            est.reset()
            sc = _render([(s.euro_pallet_boxes(width=width), x, 0.0, np.radians(yaw_deg))], seed=30 + k,
                         extra=syn.warehouse_clutter("load", x, 0.0, np.radians(yaw_deg), width=width))
            det = est.process(sc["points_base"], sc["camera_pos_base"])
            if det.status == e.Status.OK:
                worst[limit] = max(worst[limit], _err(det, x, 0.0, yaw_deg)[0])
    assert worst[0.05] < 0.02 and worst[9.0] > 0.04, worst


def test_estimator_accepts_close_neighbours(est):
    """Chồng hàng đứng cách pallet 5 cm: đó là vật khác, không phải pallet dài hơn mẫu."""
    for yaw_deg in (0.0, 12.0):
        est.reset()
        sc = _render([(PALLET, 1.5, 0.0, np.radians(yaw_deg))], seed=40,
                     extra=syn.warehouse_clutter("row_load", 1.5, 0.0, np.radians(yaw_deg), gap=0.05))
        det = est.process(sc["points_base"], sc["camera_pos_base"])
        assert det.status == e.Status.OK, det.message
        assert _err(det, 1.5, 0.0, yaw_deg)[0] < 0.02


def _fatten(Z, px, jump=0.02):
    """Camera stereo làm vật ở gần 'béo' ra ``px`` pixel, lấn lên nền phía sau. Tính trên 1/Z vì ở đó
    mặt phẳng nghiêng vẫn là mặt phẳng, nên mép lan ra mà độ nghiêng của mặt không đổi."""
    D = np.where(Z > 0, 1.0 / np.where(Z > 0, Z, 1.0), 0.0)
    for _ in range(px):
        best = D.copy()
        for axis in (0, 1):
            for step in (1, -1):
                near, far = np.roll(D, step, axis), np.roll(D, 2 * step, axis)
                edge = np.where(np.abs(near - far) < jump, 2 * near - far, near)
                best = np.where((edge - D > jump) & (near > 0), np.maximum(best, edge), best)
        D = best
    return np.where(D > 0, 1.0 / np.where(D > 0, D, 1.0), 0.0)


@pytest.mark.parametrize("scene", ["clean", "load"])
def test_estimator_tolerates_fat_stereo_edges(est, scene):
    """Mép vật béo ra 2 pixel ở ảnh 424x240 (4 pixel ở 848x480) làm hốc càng hẹp lại mỗi bên ~2 cm.
    Từ 3 pixel thì pallet trống có thể bị từ chối (hốc trông như bị chắn, đỉnh cao hơn 2 cm)."""
    from camera3d_docking.core.depth import DepthFrame, pixel_rays

    for x, yaw_deg in ((1.4, 0.0), (2.2, -15.0)):
        sc = syn.render_scene([(PALLET, x, 0.0, np.radians(yaw_deg))],
                              extra_boxes=syn.warehouse_clutter(scene, x, 0.0, np.radians(yaw_deg)))
        c = sc["camera"]
        Z = _fatten(np.nan_to_num(sc["organized_optical"][..., 2]).astype(float), 2)
        Z += np.random.default_rng(50).normal(size=Z.shape) * s.DepthNoise().sigma(Z)
        C = DepthFrame(Z, pixel_rays(c.width, c.height, c.fx, c.fy, c.cx, c.cy), 0.0).cloud().reshape(-1, 3)
        est.reset()
        det = est.process(g.transform_points(sc["T_base_optical"], C[np.isfinite(C).all(axis=1)]),
                          sc["camera_pos_base"])
        assert det.status == e.Status.OK, det.message
        dpos, dyaw = _err(det, x, 0.0, yaw_deg)
        assert dpos < 0.015 and dyaw < 1.5              # mép béo kéo lệch góc, đo được tới ~1°


def test_solid_box_with_fat_edges_is_not_a_vdock():
    """Mép béo 3 pixel làm hai bên thùng đặc xòe ra như chữ V: từng nhận nhầm, lệch góc 22°, khi mới 64% điểm khớp
    (dock thật: từ 88%)."""
    from camera3d_docking.core.depth import DepthFrame, pixel_rays

    dock = e.DockPoseEstimator(tp.template_from_boxes(s.v_dock_boxes(), "vdock"))
    rng = np.random.default_rng(126)
    x, y, yaw = rng.uniform(1.0, 2.4), rng.uniform(-0.2, 0.2), np.radians(rng.uniform(-20, 20))
    for boxes, accepted in ((s.v_dock_boxes(), True), ([s.Box((0.15, 0, 0.125), (0.3, 0.6, 0.25))], False)):
        sc = syn.render_scene([(boxes, x, y, yaw)])
        c = sc["camera"]
        Z = _fatten(np.nan_to_num(sc["organized_optical"][..., 2]).astype(float), 3)
        Z += np.random.default_rng(7).normal(size=Z.shape) * s.DepthNoise().sigma(Z)
        C = DepthFrame(Z, pixel_rays(c.width, c.height, c.fx, c.fy, c.cx, c.cy), 0.0).cloud().reshape(-1, 3)
        dock.reset()
        det = dock.process(g.transform_points(sc["T_base_optical"], C[np.isfinite(C).all(axis=1)]), sc["camera_pos_base"])
        assert (det.status == e.Status.OK) == accepted, (det.status, det.quality)


def test_benchmark_with_the_noise_of_a_real_camera(capsys):
    from camera3d_docking.tools import benchmark

    assert benchmark.main(["--quick", "--d435", "good"]) == 0
    out = capsys.readouterr().out
    assert "Nhận (OK): 6/6" in out and "2°): 0" in out


def test_benchmark_quick_runs(capsys):
    from camera3d_docking.tools import benchmark

    assert benchmark.main(["--quick"]) == 0
    assert "nhận SAI (lệch > 2 cm hoặc > 2°): 0" in capsys.readouterr().out
    assert benchmark.main(["--quick", "--scene", "solid"]) == 0
    assert "Nhận (OK): 0/6" in capsys.readouterr().out


# ------------------------------------------------------------------------ mặt trước ra khỏi tầm nhìn
def test_front_in_view_and_no_search_when_blind():
    boxes = s.euro_pallet_boxes()
    est = e.DockPoseEstimator(tp.template_from_boxes(boxes, "euro_pallet"))

    def view(x, cam_x=0.25, cam_y=0.0):
        """(thấy mặt trước?, điểm, vị trí camera, pose thật) khi pallet cách base_link x mét."""
        T = s.camera_mount(cam_x, 0.12, 0.0, cam_y)
        C = s.render_cloud(syn.default_camera(), T, s.place_boxes(boxes, x, 0.0, 0.0),
                           noise=s.DepthNoise(), rng=np.random.default_rng(0), min_range=0.2, stride=2)
        P = g.transform_points(T, C.reshape(-1, 3))
        true = g.T_from_xyz_yaw(x, 0.0, 0.0, 0.0)
        return est.front_in_view(P, T[:3, 3], true), P, T[:3, 3], true

    assert view(1.8)[0] and view(1.0)[0]
    assert not view(0.40)[0]                      # camera còn cách 0.15 m: hai khối ngoài ra khỏi ảnh
    assert view(0.20, cam_x=-0.3)[0]              # camera nằm sau tâm xe: vùng tìm lùi theo, còn thấy thì còn đo
    short = e.DockPoseEstimator(est.template, e.EstimatorParams(roi_min=(0.9, -1.5, 0.03)))
    seen, P, cam, true = view(0.80)
    assert seen and not short.front_in_view(P, cam, true)           # camera thấy, nhưng vùng tìm đã cắt mất
    assert view(1.8, cam_y=2.2)[0]                # còn xa mà vật lệch khỏi ảnh: vẫn được tìm lại
    seen, P, cam, true = view(0.10)               # camera đã qua mặt trước 0.15 m
    assert not seen
    stale = true @ g.T_from_xyz_yaw(-0.3, 0.0, 0.0, 0.0)            # pose giữ đã lệch, không bám được nữa
    wrong = est.process(P, cam, stale)            # tìm lại thì khớp vào hàng khối thứ hai
    assert wrong.status == e.Status.OK and wrong.T_base_obj[0, 3] - 0.10 > 0.5
    assert est.process(P, cam, stale, search=False).status == e.Status.BLIND
